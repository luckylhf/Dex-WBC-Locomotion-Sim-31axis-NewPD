"""Omnidirectional walking references for a robot holding a box."""
from dataclasses import replace

import numpy as np

from .carry_model import ARM_ORDER
from .omni_preview import OmniPreview


class CarryOmniPreview(OmniPreview):
    def __init__(self,calibration,arms,profile):
        # Carry references keep the start duration measured with each loaded scene.
        calibration['anchors'][0]['recipe']['first_hold'] = profile.get('first_hold_s', .75)
        self.arms=arms
        self.profile=profile
        super().__init__(calibration,profile.get('omni',{}))

    def fill(self,through):
        self.ik.data.qpos[self.ik.qadr[ARM_ORDER]]=self.arms
        super().fill(through)

    def values(self,cmd,section):
        axis=next((i for i,v in enumerate(cmd) if v),None)
        if axis is None:
            return {}
        label=(('Forward','Backward'),('Left','Right'),('Turn left','Turn right'))[axis][int(cmd[axis]<0)]
        overrides=self.profile.get(section,{}).get(label,{})
        if not overrides:
            return {}
        speeds=overrides['speeds']
        return {key:float(np.interp(abs(cmd[axis]),speeds,value))
                for key,value in overrides.items() if key!='speeds'}

    def tuning(self,cmd):
        return super().tuning(cmd) | self.values(cmd,'tuning')

    def recipe(self,cmd):
        return replace(super().recipe(cmd),**self.values(cmd,'ranges'))

    def park_trim(self,cmd,side,cfg):
        values=self.values(cmd,'parking')
        val=values.get('right' if side else 'left')
        return super().park_trim(cmd,side,cfg) if val is None else val
