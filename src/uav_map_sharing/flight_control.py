"""flight_control.py: transform sensor references into UAV motion commands.

Author: Vinicius Trindade
Date:   Nov 20, 2026
"""

from .voxel_map import Point3D


def configure_kinematic_model(sim: object, drone: int) -> None:
    """Disable the stock motor controller and dynamic model response.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Prepare a fixed-attitude UAV for bounded position commands.
    @param sim - CoppeliaSim API proxy
    @param drone - loaded Quadcopter root before attaching its sensor
    """
    for handle in sim.getObjectsInTree(drone, sim.sceneobject_script):
        sim.setBoolProperty(handle, "scriptDisabled", True)
    sim.setModelProperty(
        drone, sim.getModelProperty(drone) | sim.modelproperty_not_dynamic,
    )


def body_position(reference: Point3D, offset: Point3D) -> Point3D:
    """Convert a world-frame sensor position to a fixed-attitude body pose.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Subtract the measured body-to-sensor translation.
    @param reference - requested sensor origin in world coordinates
    @param offset - sensor origin minus body origin in world coordinates
    @return body origin in world coordinates
    """
    return tuple(value - shift for value, shift in zip(reference, offset))


def command_reference(
    sim: object, drone: int, target: int, reference: Point3D,
    offset: Point3D, kinematic: bool,
) -> None:
    """Apply a checked reference to the target marker and optional body.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Keep target and body translations in the same world frame.
    @param sim - CoppeliaSim API proxy
    @param drone - UAV model root
    @param target - detached target marker
    @param reference - checked navigation reference in world coordinates
    @param offset - fixed translation from body to navigation reference
    @param kinematic - whether the body follows the bounded reference directly
    """
    position = body_position(reference, offset)
    sim.setObjectPosition(target, position, sim.handle_world)
    if kinematic:
        sim.setObjectPosition(drone, position, sim.handle_world)
