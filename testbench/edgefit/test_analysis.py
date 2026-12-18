import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from analyze import aggregate,face_metrics
class ReportingTests(unittest.TestCase):
 def test_pairing_uses_same_observations_and_one_sample_is_not_zero_jitter(self):
  labels={'scenes':{'s':{'face':{'face_type':'top','block_level':1,'expected_marker_z_mm':110,'expected_center_z_mm':55}}}}
  def pose(x):return dict(marker=dict(x=x,y=0,z=110,a=0),block_center=dict(x=x,y=0,z=55),normal=[0,0,1])
  a={('s',str(i),'face'):pose(x) for i,x in enumerate((0,10,20))};b={('s','0','face'):pose(0),('s','1','face'):pose(0)}
  common=set(a)&set(b);paired=aggregate(face_metrics(a,common,labels));self.assertEqual(paired['mean_block_center_x_std_mm'],5)
  candidate=aggregate(face_metrics(b,common,labels));self.assertEqual(candidate['mean_block_center_3d_scatter_rms_mm'],0)
  one=aggregate(face_metrics(a,{('s','0','face')},labels));self.assertIsNone(one['mean_block_center_3d_scatter_rms_mm']);self.assertEqual(one['faces_with_repeated_observations'],0)
 def test_empty_success_set_produces_missing_metrics(self):
  result=aggregate([]);self.assertEqual(result['faces'],0);self.assertIsNone(result['block_center_z_mae_mm']);self.assertIsNone(result['mean_block_center_3d_scatter_rms_mm'])
if __name__=='__main__':unittest.main()
