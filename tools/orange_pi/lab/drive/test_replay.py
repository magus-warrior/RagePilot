"""Regression checks for the recorded player only."""
from copy import deepcopy
import json
from pathlib import Path
import sys
import unittest
from tempfile import TemporaryDirectory

from build_js import write_bundle
from pack_drive import CLIPS, ROOT, SOURCE, read
from replay_motion import recover_motion, reject_glare, facing_for_replay

from evaluate import metrics


def clip(side=-1, fixed=False):
    ego = [[i*.4,0,0] for i in range(21)]
    rows=[]
    for i in range(0,21,2):
        size=.10+i*.003
        box = [0,.40,size,.8] if side < 0 else [1-size,.40,1,.8]
        r=14-i*.4 if fixed else 10
        car=dict(u=123,k=2,seen=1,det=10,mv=0,box=box,cut=1,hid=0,rg=r,rd=r,r=r)
        rows.append(dict(i=i,p=[.9,.9],t=[car]))
    return dict(ego=ego,rows=rows)


class Replay(unittest.TestCase):
    @unittest.skipUnless((ROOT/'turn.json').is_file(), 'Private recorded drive required')
    def test_origin_issues(self):
        self.assertEqual(metrics('stop/new-queue.json'),(44,0,43,4,50,71))
        self.assertEqual(metrics('fit/motion.json'),(0,0,43,4,0,71))
        self.assertEqual(metrics('fit/glare.json'),(44,0,0,2,50,71))

    @unittest.skipUnless((ROOT/'turn.json').is_file(), 'Private recorded drive required')
    def test_rendered_queue(self):
        self.assertEqual(metrics(ROOT/'queue.json'),(0,0,0,0,0,71))

    @unittest.skipUnless((ROOT/'turn.json').is_file(), 'Private recorded drive required')
    def test_earlier_clips_keep_recorded_ego_and_observations(self):
        for name in ['rider','rain']:
            scene=read(ROOT/f'{name}.json')
            for frame, before in zip(scene, read(SOURCE.parent/'before'/f'{name}.json'), strict=True):
                self.assertTrue(frame.pop('s'))
                self.assertEqual(len(frame.pop("camera")),4)
                self.assertEqual([a[0] for a in frame.pop('a')],[a[0] for a in before.pop('a')])
                self.assertEqual(frame, before)
            obs=read(SOURCE/f'obs-{name}.json')
            self.assertEqual(recover_motion(obs),[])
            self.assertEqual(reject_glare(obs, read(SOURCE/f'face-{name}.json'), read(SOURCE/f'lamps-{name}.json')),[])

    def test_both_sides(self):
        for side in (-1,1):
            self.assertEqual(recover_motion(clip(side,True)),[])
            motion=recover_motion(clip(side))
            self.assertEqual(motion[0][0],8)
            self.assertAlmostEqual(motion[-1][-1],8)

    def test_reject_unreliable_and_discontinuous_tracks(self):
        for key,value in [('hid',1), ('seen',0), ('rd',None), ('rg',1), ('r',None)]:
            obs=clip()
            for row in obs['rows']:
                row['t'][0][key]=value
            self.assertEqual(recover_motion(obs),[])
        for cause in ['no lane','bend','new id','shrinking']:
            obs=clip()
            for row in obs['rows']:
                i=row['i']
                if cause=='no lane': row['p']=[0,0]
                if cause=='bend': obs['ego'][i][2]=i*.02
                if cause=='new id':row['t'][0]['det']=i+1
                if cause=='shrinking':row['t'][0]['box'][2]=.2-i*.003
            self.assertEqual(recover_motion(obs),[],cause)

    @unittest.skipUnless((SOURCE/"obs-queue.json").is_file(), "Private recorded drive required")
    def test_prefix(self):
        obs=read(SOURCE/'obs-queue.json')
        all_votes=recover_motion(deepcopy(obs))
        for i in (170,180,260,272,328,402,414):
            short=deepcopy(obs)
            short['rows']=[row for row in short['rows'] if row['i']<=i]
            short['ego']=short['ego'][:i+1]
            self.assertEqual(recover_motion(short),[m for m in all_votes if m[0]<=i])

    def test_white_alone_is_unchanged(self):
        obs=clip()
        q=obs['rows'][0]['t'][0]
        q.update(cut=0,box=[.3,.45,.7,.91])
        frame={'0':{'10':'head'}}
        light=[{'10':[[1,1,0],[400,500,1]]} for _ in range(21)]
        self.assertEqual(reject_glare(obs,frame,light),[])
        self.assertEqual(frame['0']['10'],'head')
        light[0]['10'][0]=[130,130,1]
        self.assertEqual(reject_glare(obs,frame,light),[(0,123)])
        self.assertEqual(frame,{'0':{}})

    def test_future_facing_stops_at_a_gap_or_id_change(self):
        for problem in ('none','gap','id','signed','full','missed'):
            obs=clip()
            rows=[dict(i=i,a=[[123,2,1,1,3.14 if i<16 else 0,int(i>=16),0,1,0]]) for i in range(0,21,2)]
            tr=obs['rows'][7]['t'][0]
            if problem=='gap': rows[7]['a']=[]
            if problem=='id': tr['det']=7
            if problem=='signed': rows[7]['a'][0][6]=1
            if problem=='full': tr['cut']=0
            if problem=='missed': tr['seen']=0
            facing_for_replay(rows,obs,[(i,123,7) for i in (16,18,20)])
            self.assertEqual(rows[0]['a'][0][4]<1,problem=='none')

    def test_newer_bundle_protected(self):
        with TemporaryDirectory() as tmp:
            p=Path(tmp)
            for part in ('scene3d.js','player.js'):
                (p/part).write_text(part)
            write_bundle(p)
            (p/'drive.js').write_bytes(b'other changes')
            with self.assertRaises(SystemExit):
                write_bundle(p)
            self.assertEqual((p/'drive.js').read_bytes(),b'other changes')


if __name__=='__main__':
    unittest.main()
