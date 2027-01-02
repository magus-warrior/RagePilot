"""Causal crossing review regressions including missing evidence and opposite motion."""
from copy import deepcopy
import unittest
import base64
import zlib
import numpy as np
from pack_drive import CLIPS, SOURCE, ROOT, read
from test_across import trajectory
import crossing as c

ALL = base64.b64encode(zlib.compress(b'\xff'*(384*640//8))).decode()
NONE = base64.b64encode(zlib.compress(b'\0'*(384*640//8))).decode()


def example(direction=1, horizon=44., shift=0.):
    obs=trajectory(direction*1.35)
    extra=[]
    for r in obs['rows']:
        i=r['i']
        r['key']=i
        r['path']=[[0,shift,0],[horizon,shift,0]]
        q=r['t'][0]
        q.update(rd=25.,rg=25.5)
        extra.append([i,i,1_000_000_000+i*50_000_000,1_000_000_000+i*50_000_000,ALL])
    return obs,extra


def run(obs,side):
    return {i:r.get('1') for i,r,p in c.review(obs,side)}


class TestCrossing(unittest.TestCase):
    @unittest.skipUnless((ROOT/'turn.json').is_file(), 'Private recorded drive required')
    def test_replay_result_missing_before(self):
        frames=read(ROOT/'turn.json')
        first=next(row for row in frames if 'across' in row)
        self.assertIn('evidence',first.keys())
        self.assertEqual(first['evidence']['28']['state'],'camera')
        self.assertFalse(first['evidence']['28']['joint'])

    def test_each_model_required_and_separate(self):
        for direction in [-1,1]:
            obs,side=example(direction)
            self.assertEqual([k for k,x in run(obs,side).items() if x and x['joint']][0],10)
            for cause in ('no_depth','conflict','no_contact','black','covered','no_road',
                          'path_short','different_path','no_path','bad_age','no_time','id'):
                a,b=deepcopy((obs,side))
                row=a['rows'][5]; q=row['t'][0]
                if cause=='no_depth':q['rd']=None
                if cause=='conflict':q['rd']=37.
                if cause=='no_contact':q['rg']=float('nan')
                if cause=='black':b[5][4]=NONE
                if cause=='covered':
                    row['t'].append(dict(q,u=3,k=0,box=[0,0,1,1]))
                if cause=='no_road':b[5][4]=None
                if cause=='path_short':row['path'][-1][0]=26
                if cause=='different_path':row['path'][-1][1]=13
                if cause=='no_path':row['path']=[]
                if cause=='bad_age':
                    row['key']=b[5][1]=9
                    b[5][3]=b[5][2]-150_000_001
                if cause=='no_time':b[5][2]=None
                if cause=='id':q['det']=888
                out=run(a,b)
                self.assertTrue(out[10]['joint'])
                if cause=='id': self.assertIsNone(out[12])
                else:
                    self.assertIsNotNone(out[12],cause)
                    self.assertFalse(out[12]['joint'],cause)
                    self.assertFalse(out[14]['joint'],cause)
                    self.assertFalse(out[16]['joint'],cause)
                    self.assertTrue(out[18]['joint'],cause)

    def test_enter_and_clear_both_directions(self):
        for sign in [-1,1]:
            a,b=example(sign)
            for i,diff in enumerate([1.6,1.6,1.6,1.61,1.60,1.59,1.60,1.99,2.01,1.61,1.60]):
                a['rows'][i]['t'][0].update(rg=16.,rd=16+diff)
            values=run(a,b)
            self.assertEqual([i for i,x in values.items() if x and x['rangeMatch']],[14,16])
            self.assertFalse(values[18]['joint'])

    def test_path_age_identity_and_step(self):
        a,b=example()
        b[5][0]+=1
        self.assertRaises(ValueError,run,a,b)
        a,b=example()
        b[5][2]=b[4][2]
        self.assertRaises(ValueError,run,a,b)
        a,b=example()
        a['rows'][5]['key']=b[5][1]=9
        b[5][3]=b[5][2]-150_000_000
        self.assertTrue(run(a,b)[12]['joint'])
        b[5][3]=b[5][2]+1
        self.assertFalse(run(a,b)[12]['joint'])
        self.assertRaises(ValueError,c.decode_mask,'eJwDAAAAAAE=')
        a,b=example()
        del a['rows'][5],b[5]
        self.assertIsNone(run(a,b)[14])

    def test_interior_bend_and_no_extension(self):
        self.assertEqual(c.overlap(np.array([[0,0],[21,6],[25,0],[40,0]]),-.1,.1,19,28),'mixed')
        self.assertEqual(c.overlap(np.array([[0,0],[25,0]]),-.1,.1,19,28),'short')
        self.assertEqual(c.overlap(np.array([[0,0],[40,-16]]),-.1,.1,19,28),'outside')

    @unittest.skipUnless((ROOT/'turn.json').is_file(), 'Private recorded drive required')
    def test_actual_recordings_and_prefix(self):
        for clip in CLIPS:
            file=SOURCE/f'obs-{clip}.json'
            obs=read(file)
            records=c.bind(ROOT/'crossing-input',clip,file)
            self.assertRaises(ValueError,c.bind,ROOT/'crossing-input',clip,SOURCE/"face-turn.json")
            out=list(c.review(obs,records))
            stored=read(ROOT/f'{clip}.json')
            for (i,result,path),f in zip(out,stored,strict=True):
                self.assertEqual(i,f['i'])
                self.assertEqual(result,f.get('evidence',{}))
                self.assertEqual(path.round(3).tolist() if path is not None else None,f.get('forecast'))
                self.assertFalse(any(r['joint'] for r in result.values()))
                self.assertEqual(bool(result),clip=='turn' and (546<=i<=634 or 646<=i<=718))
            if clip!='turn':continue
            for i in [520,544,546,600,634,636,640,646,678,680,700,716]:
                end=1+(i-264)//2
                prefix=dict(rows=obs['rows'][:end],ego=obs['ego'][:i+1])
                got=list(c.review(prefix,records[:end]))
                self.assertEqual([x[1] for x in got],[x[1] for x in out[:end]])
            table={i:v['28'] for i,v,_ in out if v}
            self.assertEqual([i for i,v in table.items() if v['rangeMatch']],list(range(680,716,2)))
            self.assertEqual(table[700]['path'],'short')
            self.assertEqual(table[646]['path'],'mixed')
