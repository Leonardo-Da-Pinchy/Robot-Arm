#!/usr/bin/python3
import copy,json,unittest
from pathlib import Path
from table_limit_compatibility import migrate,calibrated,geometry,ROOT

class TableLimitTests(unittest.TestCase):
    def setUp(self):
        self.model=(ROOT/'src/pinchy_description/urdf/pinchy_arm.urdf').read_text();self.old=json.loads((ROOT/'calibration/arm.json').read_text());self.new=copy.deepcopy(self.old)
        self.new['joints']['pen_pitch'].update(min_tick=2300,min_radians=(2300-2311)*2*3.141592653589793/4096)
        self.data=json.loads((ROOT/'calibration/table_plane.json').read_text());self.data['model_signature']=geometry.model_signature(calibrated(self.model,self.old))
    def test_limits_only_keep_all_measurements_and_fit(self):
        result=migrate(self.model,self.old,self.new,self.data)
        for key,value in self.data.items():
            if key not in ('model_signature','operating_limit_migrations'):self.assertEqual(result[key],value)
        geometry.validate(result,calibrated(self.model,self.new))
    def test_zeros_signs_and_other_mapping_changes_reject(self):
        for key,value in [('zero_tick',2312),('direction',-1),('servo_id',5)]:
            new=copy.deepcopy(self.new);new['joints']['pen_pitch'][key]=value
            with self.assertRaises(ValueError):migrate(self.model,self.old,new,self.data)
    def test_geometry_changes_and_bad_original_profile_reject(self):
        with self.assertRaises(ValueError):migrate(self.model.replace('0.0188','0.0189'),self.old,self.new,self.data)
        data=copy.deepcopy(self.data);data['model_signature']='bad'
        with self.assertRaises(ValueError):migrate(self.model,self.old,self.new,data)

if __name__=='__main__':unittest.main()
