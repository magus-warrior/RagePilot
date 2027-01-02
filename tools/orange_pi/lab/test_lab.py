import math
import unittest

import numpy as np
from colors import lamp
from context import EdgeHistory, agreement, attach, camera_car, corridor, describe, distinct, lower_corner, observe
from lead_samples import primary
from smooth import stabilize
from match_plan import match
from map_scene import inside_vehicle, position, project
from direction import ego_path, heading, lamp_vote, recent_lines


class Replay(unittest.TestCase):
  def test_nearby_people(self):
    # Two overlapping images of walkers have distinct centers. The existing
    # ground gate is wider than either person. Don't draw a second copy of
    # one walker, or a second body for a bicycle and its rider.
    def counts(second,shift,missing=False):
      frames=[]
      for i in range(10):
        first=[1,0,.8,.73,.5,.77,.66,'',True,[20,4]]
        other=[2,second,.7,.73+shift,.5,.77+shift,.66,'',True,[19.6,4.3]]
        frames.append({'objects':[first] if missing and i==4 else [first,other]})
      stabilize(frames)
      return [sum(bool(o[9]) for o in f['smooth']) for f in frames]
    self.assertEqual(counts(0,.027),[2]*10)
    self.assertEqual(counts(0,.004),[1]*10)
    self.assertEqual(counts(1,.003),[1]*10)
    self.assertEqual(counts(0,.027,True)[4],1)

  def test_paired_rider_needs_two_current_observations(self):
    frames=[]
    for i in range(12):
      person=[3,0,.75,.7,.50,.74,.65,'',True,[25,5.5]]
      bike=[4,1,.8 if i%2 else .6,.70,.57,.74,.66,'',True,[23,5.1]]
      if i==9:bike[3:7]=[.74,.57,.79,.66]
      frames.append({'objects':[person] if i==7 else [person,bike]})
    stabilize(frames)
    for i,f in enumerate(frames):
      if i not in (7,9):
        self.assertEqual(f.get('riders'),{3:4})
        self.assertEqual([o[0] for o in f['smooth'] if o[9]],[3])
        self.assertTrue(all(o[9] for o in f['objects']))
      else:
        self.assertFalse(f.get('riders'))

  def test_stop_log_match(self):
    state=dict(speed=1.5,accel=-.4,brake_pressed=False,longitudinal=True)
    sample=dict(state,t=100.55,long_active=True,planner_source='lead0',requested_accel=-.5,
                standstill=False,should_stop=False)
    self.assertEqual(match({'10':state},[sample],100)['10']['request'],-.5)
    for rows in ([sample,sample],[dict(sample,t=101)],[dict(sample,speed=1.4)],[dict(sample,brake_pressed=True)]):
      with self.assertRaises(ValueError):match({'10':state},rows,100)

  def test_rays(self):
    pose=[.001,-.012,-.024,1.216]
    sr,sp,sy=map(math.sin,pose[:3])
    cr,cp,cy=map(math.cos,pose[:3])
    for x,y in [(6,.2),(20,-3.4),(50,8)]:
      a,b=cr*y-sr*pose[-1],sr*y+cr*pose[-1]
      c=cp*x+sp*b
      depth=cy*c-sy*a
      xy=project(pose,.5+2648/1928*(sy*c+cy*a)/depth,.5+2648/1208*(cp*b-sp*x)/depth)
      self.assertAlmostEqual(xy[0],x)
      self.assertAlmostEqual(xy[1],y)

  def test_exclusions(self):
    pose=[0,0,0,1.2]
    for kind,score,l,b in [(9,.9,.4,.8),(2,.9,.4,.4),(2,.9,0,.8),(2,.9,.4,1),(2,.2,.4,.8)]:
      self.assertIsNone(position(pose,[1,kind,score,l,.2,.6,b]))

  def test_color(self):
    for rgb,expected in [([255,30,30],'R'),([20,240,235],'G'),([240,190,30],'Y'),([255]*3,'?')]:
      im=np.full((30,20,3),rgb,dtype=np.uint8)
      self.assertEqual(lamp(im,(0,0,1,1)),expected)
    im[:15]=[255,40,55]
    im[15:]=[30,245,225]
    self.assertEqual(lamp(im,(0,0,1,1)),'?')


  def test_wide_crossing_excludes_flat_and_clipped(self):
    pose=[0,0,0,1.2]
    # At 15 m a five-metre side profile is wider than a front view.
    b=.5+1.2*2648/1208/15
    w=5*2648/1928/15
    for height,expected in [(1.6,True),(.6,False),(7,False)]:
      o=[8,2,.8,.5-w/2,b-height*2648/1208/15,.5+w/2,b]
      self.assertEqual(position(pose,o) is not None,expected)
      o[3]=0
      self.assertIsNone(position(pose,o))

  def test_occluded_contact(self):
    car=[1,2,.8,.3,.3,.7,.8]
    person=[2,0,.5,.4,.4,.45,.5]
    self.assertTrue(inside_vehicle(person,[car]))
    person[6]=.79
    self.assertFalse(inside_vehicle(person,[car]))

  def test_stationary_and_sweeping_side_profile(self):
    path=[(0,0,0,0)]*21
    for v,expected in [(0,[90,'axis']),(-7,[-90,'cross']),(7,[90,'cross'])]:
      rows=[(i,self.side(16,(i-10)*v*.05)) for i in range(21)]
      self.assertEqual(heading(rows,path,[{}]*21,10)[:2],expected)
      # With no motion observation the sign stays unresolved.
      self.assertEqual(heading(rows,[None]*21,[{}]*21,10)[1],'axis')

  @staticmethod
  def side(x,y):
    return [7,2,.9,.3,.45,.7,.665,'',True,[x,y],1,False]

  def test_ego_turn_does_not_look_like_a_crossing(self):
    n=17
    for sign in (-1,1):
      frames=[{'speed':12} for _ in range(n)]
      trace={str(i):dict(frame=i,time=(i+1)*50_000_000,location=(i+1)*50_000_000,
                         speed=5,yaw=.4*sign,std=.02,vy=0) for i in range(n)}
      path=ego_path(frames,0,trace)
      rows=[]
      for i,(_,x,y,a) in enumerate(path):
        dx,dy=19-x,-y
        rows.append((i,self.side(dx*math.cos(a)+dy*math.sin(a),dy*math.cos(a)-dx*math.sin(a))))
      self.assertEqual(heading(rows,[(0,0,0,0)]*n,[{}]*n,8)[1],'cross')
      self.assertEqual(heading(rows,path,[{}]*n,8)[1],'axis')
      trace['8']['location']-=250_000_000
      path=ego_path(frames,0,trace)
      self.assertIsNone(path[8])
      self.assertNotEqual(path[7][0],path[9][0])

  def test_short_stationary_camera_sweep(self):
    # Two edges moving in opposite directions may just be a growing box.
    path=[(0,0,0,0)]*5
    for sign in (-1,1):
      rows=[]
      for i in range(5):
        o=self.side(16,0)
        o[3]+=(i-2)*.04*sign
        o[5]+=(i-2)*.04*sign
        rows.append((i,o))
      self.assertEqual(heading(rows,path,[{}]*5,2)[:2],[sign*90,'sweep'])
      self.assertEqual(heading(rows,path[:3]+[None,path[4]],[{}]*5,2)[1],'axis')
      for i,o in rows:o[3]-=(i-2)*.08*sign
      self.assertEqual(heading(rows,path,[{}]*5,2)[1],'axis')

  def test_single_red_flash_cannot_assign_side(self):
    rows=[(i,self.side(16,1)) for i in range(13)]
    lamps=[{} for i in rows]
    lamps[3]={'7':[[105,0,0],[0,0,0]]}
    self.assertEqual(heading(rows,[None]*13,lamps,6)[1],'axis')
    self.assertEqual(heading(rows,[None]*13,[lamps[3]]*13,6)[:2],[90,'end'])

  def test_pair_vote(self):
    self.assertEqual(lamp_vote([[8,9,1],[1,2,0]]),'rear')
    self.assertEqual(lamp_vote([[0,0,0],[24,17,1]]),'front')
    self.assertIsNone(lamp_vote([[0,0,0],[24,17,0]]))

  def test_history_stops_at_motion_gap(self):
    def sample(i):
      return dict(lines=[[[0,-2],[4,-2]],[]],outerFit=[[0,[]],[0,[]]],edgesFit=[[0,[]],[0,[]]])
    frames=[sample(i) for i in range(6)]
    path=[(int(i>2),i,0,0) if i!=2 else None for i in range(6)]
    recent_lines(frames,path)
    self.assertEqual(frames[5]['lines'][0][0],[-2,-2])
    self.assertEqual(frames[3]['lines'][0][0],[0,-2])
    self.assertFalse(frames[5]['lines'][1])



class Context(unittest.TestCase):
  def setUp(self):
    self.car = [1, 2, .9, .35, .45, .65, .87, '', True, [8., 0., 7.8, 8.3]]
    self.person = [3, 0, .7, .72, .48, .77, .65, '', True, [20., 4., 19., 21.]]
    self.scene = dict(left=.9, right=.85, road=dict(
      path=[(0., 0.), (12., 0.)], lines=[[(0., y), (30., y)] for y in (-1.7, 1.7)]))
    self.vehicle = (self.car, 'path')

  def test_closer_crossing_never_disappears_behind_lead_rule(self):
    # A lead can be present when a person is closer than it.
    person = [3, 0, .9, .45, .35, .55, .94, '', True, [4., 0., 3.9, 4.1]]
    for car in (None, self.vehicle):
      p = describe(person, car, self.scene)
      self.assertEqual(p['side'], 'overlap')
      self.assertEqual(p['order'], 'closer' if car else 'unknown')

  def test_beyond_lateral_and_uncertain_are_independent(self):
    self.assertEqual(describe(self.person, self.vehicle, self.scene),
                     dict(id=3, x=20., y=4., side='right', cue='lane', order='beyond'))
    self.person[9] = [20., -4., 19., 21.]
    self.assertEqual(describe(self.person, self.vehicle, self.scene)['side'], 'left')
    self.scene['left'] = .2
    self.assertIsNone(corridor(self.scene, 20.))
    self.assertEqual(describe(self.person, self.vehicle, self.scene)['side'], 'unknown')
    self.person[9] = None
    self.assertEqual(describe(self.person, self.vehicle, self.scene)['order'], 'unknown')

  def test_projected_feet_inside_candidate(self):
    self.person[3:7] = [.48, .4, .52, .7]
    p = describe(self.person, self.vehicle, self.scene)
    self.assertEqual((p['order'], p['side']), ('hidden', 'unknown'))

  def test_camera_choice_does_not_use_log(self):
    neighbor = self.car[:9]+[[7., 3., 6.9, 7.1]]
    neighbor[0] = 10
    v = camera_car(self.scene, [neighbor, self.car], {})
    self.assertEqual(v, self.vehicle)
    self.assertEqual(agreement(v, dict(source='radar', gap=6.5, right=0)), 'both')
    self.assertEqual(agreement(v, dict(source='radar', gap=6.5, right=3)), 'different')
    self.assertEqual(agreement(v, {'source':'none'}), 'camera')
    self.assertEqual(agreement(None, {'source':'none'}), 'empty')
    self.assertEqual(agreement(v, None), 'unknown')
    neighbor[9][1] = .2
    self.assertIsNone(camera_car(self.scene, [neighbor, self.car], {}))

  def test_oncoming_and_rear_cues(self):
    def choice(lamps, history=()):
      return camera_car(self.scene, [self.car], {'1':lamps}, history)
    self.assertIsNone(choice([[0, 0, 0], [130, 210, 1]]))
    self.assertIsNone(choice([[0, 0, 0], [274, 0, 0]], {'1'}))
    self.assertEqual(choice([[45, 50, 1], [300, 100, 1]], {'1'}), self.vehicle)
    self.car[8] = False
    self.assertIsNone(camera_car(self.scene, [self.car], {}))

  def test_curve_and_path_end(self):
    self.scene['road']['path'] = [(0, 0), (20, 6.5)]
    self.assertEqual(describe(self.person, None, self.scene)['side'], 'unknown')
    self.person[9] = [18., 5.8, 17., 19.]
    self.assertEqual(describe(self.person, None, self.scene)['side'], 'overlap')

  def test_fresh_empty_is_different_from_missing_or_stale(self):
    row = dict(ts=dict(modelV2=1_000_000_000, radarState=960_000_000), mono=1.01, bad=[], radar_leads=[])
    self.assertEqual(primary(row), {'source':'none'})
    for override in (dict(bad=['radarState']), dict(bad=['modelV2']), dict(mono=2.0),
                     dict(mono=.9), dict(radar_leads=None), dict(ts={}), dict(radar_leads=[{'slot':0}])):
      self.assertIsNone(primary(dict(row, **override)))
    lead = dict(slot=0, gap=6, lateral=-.4, radar=True, model_ns=950_000_000)
    self.assertEqual(primary(dict(row, radar_leads=[lead])), dict(source='radar', gap=6, right=.4))
    lead['radar'] = False
    self.assertEqual(primary(dict(row, radar_leads=[lead]))['source'], 'model')
    for stamp in (0, 700_000_000, 1_100_000_000):
      self.assertIsNone(primary(dict(row, radar_leads=[dict(lead, model_ns=stamp)])))

  def test_crop_track_confirmation_and_reset(self):
    history = {}
    def add(score, side=0):
      tiles = [[], []]
      if score:
        tiles[side].append([2, 0, score, .72, .48, .77, .65])
      return observe(tiles, [0., 0., 0., 1.2], [], history)
    self.assertFalse(add(.8))
    self.assertFalse(add(.7, 1))
    self.assertIsNone(add(.45, 1)[0][9])
    self.assertIsNotNone(add(.45, 1)[0][9])
    self.assertFalse(add(None))
    self.assertFalse(add(.8, 1))

  def test_deduplicate_across_views(self):
    duplicate = self.person.copy()
    duplicate[0] = -35
    self.assertFalse(distinct([self.person], [duplicate]))
    duplicate[3] += .037
    duplicate[5] += .037
    self.assertEqual(distinct([self.person], [duplicate]), [duplicate])

  def test_ambiguous_wheel_and_visible_person_at_door(self):
    suv = [150, 2, .83, .115, .426, .303, .705]
    wheel = [243, 0, .65, .28, .539, .308, .681]
    self.assertTrue(lower_corner(wheel, [suv]))
    self.assertFalse(lower_corner([223, 0, .7, .931, .514, .970, .668],
                                  [[144, 2, .895, .799, .52, 1., .664]]))
    self.assertFalse(lower_corner([3, 0, .7, .29, .49, .32, .8], [suv]))
    self.assertFalse(lower_corner(self.person, [self.car]))

  def test_loss_and_reappearance_both_directions(self):
    for sign in (-1, 1):
      edge = EdgeHistory()
      def step(i, offset):
        u = .5+sign*(.15+offset)
        p = self.person.copy()
        p[3], p[5] = u-.02, u+.02
        return edge.update(i, self.vehicle, [p], [dict(order='beyond')])
      for i in range(9):
        self.assertIsNone(step(i, .08-.008*i))
      self.assertEqual(edge.update(9, self.vehicle, [], []), 1)
      self.assertEqual(edge.update(10, self.vehicle, [], []), 2)
      self.assertIsNone(step(11, -.32))
      self.assertIsNone(edge.update(12, self.vehicle, [], []))

  def test_no_ghost_on_missing_or_discontinuous_frames(self):
    for kind in ('missing', 'gap', 'change'):
      edge = EdgeHistory()
      for i in range(9):
        p = self.person.copy()
        p[3], p[5] = .71-.006*i, .76-.006*i
        edge.update(i, self.vehicle, [p], [dict(order='beyond')])
      new = (self.car.copy(), 'path')
      if kind == 'change':
        new[0][0] = 44
      self.assertIsNone(edge.update(11 if kind=='gap' else 9, None if kind=='missing' else new, [], []))

  def test_wrong_or_missing_views_fail(self):
    for zoom in ([], [dict(frame=1, views=[[], [], []])], [dict(frame=0, views=[[], []])],
                 [dict(frame=0, views=[[self.person], [], []])]):
      with self.assertRaises(ValueError):
        attach([{'objects':[]}], {}, [{}], {}, zoom)


if __name__=='__main__': unittest.main()
