"""Apply measured load compensation to the waist and pelvis reference."""
from gait import contract
from .carry_omni import CarryOmniPreview
from .omni_preview import yaw_rot


class CarryPayloadPreview(CarryOmniPreview):
    def __init__(self,calibration,arms,profile):
        self.lean_reference=None
        super().__init__(calibration,arms,profile)

    def com_at(self,index):
        center=super().com_at(index)
        if self.lean_reference is None:
            return center
        pitch,shift=self.lean_reference
        waist=contract['joint_names'].index('waist_pitch_joint')
        self.ik.data.qpos[self.ik.qadr[waist]]=pitch
        return center+shift*yaw_rot(self.yaw[index])[:2,0]
