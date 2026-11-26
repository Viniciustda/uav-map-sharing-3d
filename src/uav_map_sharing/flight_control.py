from .voxel_map import Point3D


def configure_kinematic_model(sim: object, drone: int) -> None:
    """Disable the stock motor controller and dynamic model response."""
    for handle in sim.getObjectsInTree(drone, sim.sceneobject_script):
        sim.setBoolProperty(handle, "scriptDisabled", True)
    sim.setModelProperty(
        drone, sim.getModelProperty(drone) | sim.modelproperty_not_dynamic,
    )


def body_position(reference: Point3D, offset: Point3D) -> Point3D:
    """Convert a world-frame sensor position to a fixed-attitude body pose."""
    return tuple(value - shift for value, shift in zip(reference, offset))


def command_reference(
    sim: object, drone: int, target: int, reference: Point3D,
    offset: Point3D, kinematic: bool,
) -> None:
    """Apply a checked reference to the target marker and optional body."""
    position = body_position(reference, offset)
    sim.setObjectPosition(target, position, sim.handle_world)
    if kinematic:
        sim.setObjectPosition(drone, position, sim.handle_world)
