"""Local actuator programs. Numerical trials have no execution permission."""

from copy import copy

import numpy as np
from scipy.spatial.transform import Rotation

from .gate import ControlError
from .packet import Motion


def feedback_step(controller, execution, frame):
    """Prepare a valve/acceleration command without spending ungranted actuator time.

    The QP can move the *planned* endpoints and reserve plume exposure while
    searching. Publish those changes only when this exact slice is committed.
    """
    rig = controller.rig
    drive = rig.swivel
    old_budget = controller.budget
    if drive:
        previous = drive.start, drive.end, rig.steering_axes
    controller.budget = copy(old_budget)
    try:
        cmd = controller.step(
            frame.q,
            frame.dq,
            Rotation.from_quat(frame.attitude, scalar_first=True),
            frame.omega,
            frame.velocity + controller.req.cruise,
            disabled=frame.disabled,
            touches=frame.touches,
        )
        if np.any(abs(cmd.torque) > rig.effort * 1.00001) or cmd.torque[rig.passive].any():
            raise ControlError("Invalid predicted motor load")
        motion = Motion.feedback(rig, cmd)
        budget = controller.budget
    finally:
        if drive:
            drive.start, drive.end, rig.steering_axes = previous
        controller.budget = old_budget
    accepted = execution.dispatch(rig, motion)
    if drive:
        drive.start, drive.end = accepted.steering
    controller.budget = budget
    return accepted, cmd.ms
