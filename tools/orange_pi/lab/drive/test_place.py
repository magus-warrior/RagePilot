import unittest; from place import *
POSE=np.array([0,0,0,1.2])
def box(x,y,a,L=4.6,W=1.85,H=1.58):
    c=corners(x,y,a,L,W); u,v,_=project(POSE,np.r_[c[:,0],c[:,0]],np.r_[c[:,1],c[:,1]],np.r_[np.zeros(4),np.full(4,H)]); return [u.min(),v.min(),u.max(),v.max()]
def drive(car,speed=6.,n=30,lines=True,road=0.):
    """Synthetic clip with a known answer."""
    ego=np.array([[speed*i/20,0,0] for i in range(2*n)]); g=np.arange(0,77,3.); ln=lambda y:[[float(x),y,0.] for x in g]; R=[]
    for k in range(n):
        i=2*k; x,y,a,vx=car(i/20); lx=x-ego[i,0]; B=box(lx,y,a); b=(B[0]+B[2]-1)/2*1928/2648; r=float(face(np.array([lx]),np.array([y]),np.array([a]),4.6,1.85,b)[0])
        if B[2]>.99 or B[0]<.01: continue
        R.append(dict(i=i,key=i,pose=POSE.tolist(),ok=True,p=[.9,.9] if lines else [0,0],lines=[ln(-1.7),ln(1.7)],outer=[[.9 if lines else 0,ln(-5.1)],[.9 if lines else 0,ln(5.1)]],edges=[[0,ln(-8)],[0,ln(8)]],path=ln(0.),
            t=[dict(u=1,k=2,det=1,mv=int(abs(vx)>.5),hits=k+3,seen=1,age=0.,born=0,X=[x-2.3,y],v=[vx,0.],box=B,rd=r,rg=r,r=r,sr=.5,hid=0,cut=0)]))
    return place(dict(ego=ego.tolist(),rows=R))[1][-1]
class T(unittest.TestCase):
    def near(s,c,x,y,a,d=.5,w=.12): q=c[2][0]; s.assertLess(np.hypot(q['x']-x,q['y']-y),d); s.assertLess(axis(q['a'],a),w)
    def test_parked_parallel(s): s.near(drive(lambda t:(30,5.5,0.,0.)),30,5.5,0.)
    def test_parked_perpendicular_in_a_lot(s): s.near(drive(lambda t:(30,6.,np.pi/2,0.),lines=False),30,6.,np.pi/2)
    def test_next_lane_stays_in_its_lane(s): c=drive(lambda t:(17+6*t,3.4,0.,6.)); s.near(c,c[2][0]['x'],3.4,0.,.25)
    def test_lane_change_is_not_pinned(s): c=drive(lambda t:(14+6*t,3.4-min(3.4,max(0,t-.6)*1.7),0.,6.)); s.assertLess(abs(c[2][0]['y']),.75)
    def test_oncoming_faces_us(s): c=drive(lambda t:(60-8*t,-3.4,np.pi,-8.),speed=5,n=24); s.assertLess(abs(wrap(c[2][0]['a']-np.pi)),.15)
    def test_parked_shoulder_is_not_moving_when_we_close_fast(s):
        for v in (8.,14.,20.): c=drive(lambda t:(52.,5.6,0.,0.),speed=v,n=int(20*34/v/2)); s.assertEqual(c[2][0]['mv'],0,v)
    def test_touching_cars_separate(s):
        a=Car(dict(u=1,k=2)); b=Car(dict(u=2,k=2)); a.age=b.age=0; a.n=b.n=9; a.out=np.array([20.,0,0]); b.out=np.array([20.,1.5,0]); K=apart([a,b],np.zeros(3)); s.assertEqual(len(K),2); s.assertEqual(sat(corners(*K[0].at,0,4.6,1.85),corners(*K[1].at,0,4.6,1.85))[0],0)
if __name__ == "__main__": unittest.main()
