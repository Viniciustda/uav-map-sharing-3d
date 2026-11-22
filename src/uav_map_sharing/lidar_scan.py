"""lidar_scan.py: read timestamped VPL-16 rays including range-limit misses.

Author: Vinicius Trindade
Date:   Nov 20, 2026
"""

from math import ceil, isfinite, pi, sqrt
import re
from struct import pack, unpack

from .coppelia_sensor import transform_points
from .voxel_map import Point3D


def configure_sensor_frequency(sim: object, lidar: int, frequency: float) -> None:
    """Set the rotation frequency in the installed sensor's Lua controller.

    @author Vinicius Trindade
    @date Nov 21, 2026
    @brief Match the simulated acquisition rate to the Python scan schedule.
    @param sim - CoppeliaSim API proxy
    @param lidar - loaded VPL-16 model root
    @param frequency - complete rotations per second
    """
    if not isfinite(frequency) or frequency <= 0:
        raise ValueError("LiDAR frequency must be finite and positive")
    if frequency * sim.getSimulationTimeStep() > 1:
        raise ValueError("LiDAR frequency exceeds one rotation per simulation step")
    controllers = []
    for script in sim.getObjectsInTree(lidar, sim.sceneobject_script):
        source = sim.getScriptStringParam(script, sim.scriptstringparam_text)
        if "simVision.createVelodyneVPL16" in source:
            controllers.append((script, source))
    if len(controllers) != 1:
        raise RuntimeError("expected one VPL-16 rotation controller")
    script, source = controllers[0]
    updated, count = re.subn(
        r"(?m)^(\s*)frequency\s*=\s*[0-9.]+[^\r\n]*",
        (
            rf"\g<1>frequency={frequency:g} "
            "-- Vinicius Trindade - UAV Map Sharing 3D - Nov 21, 2026 - Set scan rate."
        ),
        source,
    )
    if count != 1:
        raise RuntimeError("unsupported VPL-16 frequency assignment")
    sim.setScriptStringParam(script, sim.scriptstringparam_text, updated)


def configure_range_sensor(
    sim: object, lidar: int, resolution: float, maximum_range: float,
) -> None:
    """Configure a finite mapping horizon and acquisition-frame packets.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Retain the VPL-16 channels and bound horizontal ray spacing.
    @param sim - CoppeliaSim API proxy
    @param lidar - loaded VPL-16 model root
    @param resolution - occupancy voxel edge in meters
    @param maximum_range - finite radial mapping horizon in meters
    """
    if not all(isfinite(value) and value > 0
               for value in (resolution, maximum_range)):
        raise ValueError("resolution and maximum range must be finite and positive")
    samples = ceil((pi / 2) * maximum_range / resolution) + 1
    for sensor in sim.getObjectsInTree(lidar, sim.sceneobject_visionsensor):
        sim.setObjectFloatParam(
            sensor, sim.visionfloatparam_far_clipping, maximum_range,
        )
        for script in sim.getObjectsInTree(sensor, sim.sceneobject_script):
            source = sim.getScriptStringParam(script, sim.scriptstringparam_text)
            if "velodyneDataFromWorkImg" not in source:
                continue
            source = source.replace("{1000,16}", "{" + str(samples) + ",16}")
            source = source.replace("return retVal", """
    -- Vinicius Trindade - UAV Map Sharing 3D - Nov 20, 2026 - Store ray acquisition pose.
    local acquisition={sim.getSimulationTime()}
    for _,value in ipairs(sim.getObjectMatrix(inData.handle,sim.handle_world)) do
        acquisition[#acquisition+1]=value
    end
    retVal.packedPackets[#retVal.packedPackets+1]=sim.packFloatTable(acquisition)
    return retVal""")
            sim.setScriptStringParam(script, sim.scriptstringparam_text, source)


def decode_rays(
    packet: list[float], matrix: list[float], maximum_range: float,
    mapping_range: float | None = None,
) -> tuple[list[Point3D], list[Point3D]]:
    """Separate finite obstacle returns from measured range-limit rays.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Transform beam endpoints using their acquisition pose.
    @param packet - beam counts followed by packed XYZ and range values
    @param matrix - vision sensor world transform when the rays were acquired
    @param maximum_range - configured sensor range in meters
    @param mapping_range - optional shorter radial integration horizon
    @return world-frame obstacle hits and free-ray endpoints
    """
    if len(packet) < 2 or len(packet) != 2 + 4 * int(packet[0] * packet[1]):
        raise ValueError("invalid VPL-16 ray packet")
    limit = unpack("f", pack("f", maximum_range))[0]
    horizon = maximum_range if mapping_range is None else min(mapping_range, maximum_range)
    if not isfinite(horizon) or horizon <= 0:
        raise ValueError("mapping range must be finite and positive")
    hits = []
    misses = []
    for index in range(2, len(packet), 4):
        coordinates = packet[index:index + 3]
        length = sqrt(sum(value * value for value in coordinates))
        if length > horizon:
            coordinates = [value * horizon / length for value in coordinates]
        point = transform_points(coordinates, matrix)[0]
        destination = (hits if packet[index + 3] < min(limit, horizon)
                       else misses)
        destination.append(point)
    return hits, misses


class RangeScanReader:
    """Read each acquired sensor quadrant once.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Preserve range misses and the original pose of every quadrant.
    """

    def __init__(self, sim: object, lidar: int,
                 mapping_range: float | None = None) -> None:
        """Cache sensor handles and their configured ranges.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Initialize acquisition timestamps before starting flight.
        @param self - scan reader
        @param sim - CoppeliaSim API proxy
        @param lidar - configured VPL-16 root
        @param mapping_range - optional radial integration horizon in meters
        """
        self.sensors = sim.getObjectsInTree(lidar, sim.sceneobject_visionsensor)
        self.ranges = {
            sensor: sim.getObjectFloatParam(sensor, sim.visionfloatparam_far_clipping)
            for sensor in self.sensors
        }
        self.mapping_range = mapping_range
        self.timestamps = {}

    def read(self, sim: object) -> list[tuple[Point3D, list, list]]:
        """Collect newly acquired quadrants with their own optical origins.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Ignore quadrants already integrated in the current pose history.
        @param self - scan reader
        @param sim - CoppeliaSim API proxy
        @return origin, hit points and miss endpoints for each new quadrant
        """
        scans = []
        for sensor in self.sensors:
            packets = sim.readVisionSensor(sensor)
            if isinstance(packets, int) or len(packets) < 4:
                continue
            acquisition = packets[3]
            if len(acquisition) != 13:
                raise ValueError("missing ray acquisition transform")
            stamp = acquisition[0]
            if self.timestamps.get(sensor) == stamp:
                continue
            self.timestamps[sensor] = stamp
            matrix = acquisition[1:]
            hits, misses = decode_rays(
                packets[2], matrix, self.ranges[sensor], self.mapping_range,
            )
            scans.append(((matrix[3], matrix[7], matrix[11]), hits, misses))
        return scans
