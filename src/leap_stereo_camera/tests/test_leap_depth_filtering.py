#!/usr/bin/env python3
"""No hardware needed: exercise spatial, temporal, L/R consistency and geometry."""
import importlib.util
from pathlib import Path
import tempfile

import cv2
import numpy as np
import yaml

SCRIPT = Path(__file__).resolve().parents[1] / 'tools' / 'leap_depth_live.py'
spec = importlib.util.spec_from_file_location('leap_depth_live', SCRIPT)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


def get_pipe(tmp, **kwargs):
    w,h,f,B=640,240,400,0.04
    k=[[f,0,w/2],[0,f,h/2],[0,0,1]]
    path=tmp/'calib.yaml'
    path.write_text(yaml.safe_dump(dict(image_width=w,image_height=h,
        K1=k,K2=k,D1=[0]*5,D2=[0]*5,R=np.eye(3).tolist(), T_m=[[-B],[0],[0]])))
    return mod.LiveStereoDepth(path,alpha=0.7,min_depth=.1,max_depth=1.2,
                               num_disparities=96,**kwargs)


def main():
    with tempfile.TemporaryDirectory() as td:
        pipe=get_pipe(Path(td), lr_check=True, temporal_window=5,spatial_window=3)
        rng=np.random.default_rng(912)
        l=rng.integers(0,256,(240,640),dtype=np.uint8)
        r=np.zeros_like(l)
        r[:,:-64]=l[:,64:]
        for _ in range(5):
            left, right, disp, z=pipe.compute(l,r)
            assert z.shape == (240,640)
            v=z[40:200,250:500]
            finite=np.isfinite(v)
            assert finite.mean() > .7
            assert abs(float(np.median(v[finite]))-.25)<.01
        assert pipe.last_stats['lr_valid'] <= pipe.last_stats['raw_valid']
        assert pipe.history[-1].shape == (240,640)
        assert len(pipe.history)==5
        # Strong current-frame change is not averaged into the old distance.
        history_val=np.array([[20.0]],dtype=np.float32)
        pipe.reset_filters()
        for x in [20.0,20.5,19.5,20.25,20.75]:
            out=pipe.temporal_median(np.array([[x]],dtype=np.float32))
        assert abs(float(out[0,0])-20.25)<.001, out
        out=pipe.temporal_median(np.array([[65.0]],dtype=np.float32))
        assert float(out[0,0])==65.0, 'motion must not be smeared'
        out=pipe.temporal_median(np.array([[np.nan]],dtype=np.float32))
        assert np.isnan(out[0,0]), 'missing depth must NOT be filled from history'
        # Spatial filter preserves shape and never fills invalid hole.
        inp=np.full((12,15),40,dtype=np.float32)
        inp[5,6]=np.nan; inp[3,9]=47
        spatial=pipe.masked_spatial_median(inp,3,2)
        assert spatial.shape==inp.shape
        assert np.isnan(spatial[5,6])
        assert abs(float(spatial[3,9])-47)<1e-5, 'depth discontinuity preserved'
        # L/R cross-check rejects an intentionally corrupted correspondence.
        y,x=100,300
        dl=np.full((240,640),64.0,dtype=np.float32)
        dr=np.full((240,640),-64.0,dtype=np.float32)
        assert pipe.left_right_mask(dl,dr)[y,x]
        dr[y,x-64]=-58.0
        assert not pipe.left_right_mask(dl,dr)[y,x]
        # Reset history on changes that would otherwise mix coordinate frames.
        pipe.temporal_median(np.full((1,1),9,dtype=np.float32))
        pipe.set_alpha(.8)
        assert len(pipe.history)==0
        pipe.temporal_median(np.full((1,1),9,dtype=np.float32))
        pipe.set_disparities(128)
        assert len(pipe.history)==0
        pipe.temporal_median(np.full((1,1),9,dtype=np.float32))
        pipe.set_contrast('clahe')
        assert len(pipe.history)==0
        pipe.set_lr_check(False)
        assert pipe.lr_check is False
        print('PASS live stereo filters: right disparity check; median 5; motion gate; '
              'no stale fill; spatial edge preservation; 640x240; geometry reset')

if __name__=='__main__':
    main()
