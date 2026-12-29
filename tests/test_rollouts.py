import itertools
from fractions import Fraction
from math import comb
import numpy as np
import pytest
from kinetape import Edit, Tape
from kinetape.verify import verify


class Puck:
    radius = 1.
    def step(self,t,i,state,a,ids,near):
        ids = tuple(ids)
        assert tuple(sorted(set(ids))) == ids and i not in ids
        return [state[0]+a[0],state[1]+a[1],state[2]+sum(j+1 for j in ids)]


def score(t,i,s,a,ids,near,new):
    return int(new[2]) - (5 if len(ids)>1 else 0) - int(i*a[1])


def test_new_new_and_absence():
    # Neither singleton has a neighbor. Both actions together create one.
    tape = Tape(Puck(),[[-2.,0.,0.],[2.,0.,0.]],np.zeros((2,2,2)))
    opts = [[Edit(0,0,[1.5,0.])],[Edit(0,1,[-1.5,0.])]]
    fam = tape.compile(opts,score)
    assert [fam.score(i) for i in range(4)] == [0,0,0,3]
    assert fam.shapley() == [Fraction(3,2)]*2
    assert fam.optimize()[:2] == (3,3)
    assert verify(tape,opts,score,fam.program)>0
    assert fam.states(3).tobytes()==tape.fork(sum(opts,[])).states.tobytes()
    # Conversely, removing an edge changes an agent who never moved.
    old = Tape(Puck(),[[0.,0.,0.],[1.,0.,0.]],np.zeros((2,2,2)))
    edit = [Edit(0,0,[-1.,0.])]
    assert old.fork(edit).states[-1,1,2] == 1
    assert old.compile([edit],score).states(1).tobytes()==old.rerun(edit).states.tobytes()


def test_rounded_boundary_and_subnormal_state():
    q = Tape(Puck(),[[-1e-17,0.,0.],[1.,0.,0.]],np.zeros((2,2,2)))
    assert q.states[1,1,2] == 1
    assert verify(q,[],score,q.compile([],score).program) == 4
    class Echo:
        radius=1.
        def step(self,t,i,s,a,ids,near):
            return [a[0],s[1]]
    q = Tape(Echo(),[[0.,-0.]],np.zeros((1,1,1)))
    fam=q.compile([[Edit(0,0,[-0.])]])
    assert fam.states(0).tobytes()!=fam.states(1).tobytes()
    assert np.signbit(fam.states(1)[1,0,0])


class Feedback:
    radius = 1.125
    def step(self,t,i,s,a,ids,near):
        vx=0.5*s[2]+a[0]
        vy=0.5*s[3]+a[1]
        for j,p in zip(ids,near):
            vx+=0.12*(s[0]-p[0])
            vy+=0.12*(s[1]-p[1])
        return [s[0]+vx,s[1]+vy,vx,vy]


def value(t,i,s,a,ids,near,new):
    return round(new[0]*21)-len(ids)**2+int(new[3]<0)


def exhaustive(start,actions,model):
    states=[start]
    u=0
    for t,act in enumerate(actions):
        old=states[-1]
        new=[]
        for i,(s,a) in enumerate(zip(old,act)):
            ids=np.array([j for j,p in enumerate(old) if i!=j and
                          sum((p[:2]-s[:2])**2) <= model.radius**2],dtype=int)
            ns=model.step(t,i,s,a,ids,old[ids])
            u+=value(t,i,s,a,ids,old[ids],ns)
            new.append(ns)
        states.append(np.array(new))
    return np.array(states),u


@pytest.mark.parametrize("seed",range(14))
def test_random_all_subsets(seed):
    rng=np.random.default_rng(seed)
    h,n,k=5,7,5
    start=rng.uniform(-1.9,1.9,(n,4));start[:,2:]=0
    seq=rng.uniform(-0.25,0.25,(h,n,2))
    tape=Tape(Feedback(),start,seq)
    loc=rng.choice(h*n,(k,2),replace=False)
    switches=[[Edit(int(x//n),int(x%n),rng.uniform(-2.,2.,2)) for x in pair] for pair in loc]
    fam=tape.compile(switches,value,fold=seed%2==0)
    assert verify(tape,switches,value,fam.program)>0
    totals=[]
    for m in range(1<<k):
        edits=[e for b,g in enumerate(switches) if m>>b&1 for e in g]
        actions=seq.copy()
        for e in edits:
            actions[e.t,e.i]=e.action
        states,total=exhaustive(start,actions,Feedback())
        assert fam.states(m).tobytes()==states.tobytes()==tape.fork(edits).states.tobytes()
        assert fam.score(m)==total
        totals.append(total)
    shap=[sum(Fraction(totals[x|1<<j]-totals[x],k*comb(k-1,x.bit_count()))
              for x in range(1<<k) if not x>>j&1) for j in range(k)]
    assert fam.shapley()==shap
    x,best,_=fam.optimize()
    assert totals[x]==best==max(totals)


def test_bounds_errors_and_budget():
    base = Tape(Puck(),np.zeros((2,3)),np.zeros((2,2,2)))
    e=Edit(0,1,[1,2])
    with pytest.raises(ValueError,match='overlap'):
        base.compile([[e],[e]])
    with pytest.raises(ValueError,match='frontier'):
        base.compile([[e]],frontier=1)
    with pytest.raises(ValueError,match='limit'):
        base.compile([[e]],calls=4)
    with pytest.raises(IndexError):
        base.fork([Edit(-1,0,[0,0])])
    with pytest.raises(ValueError):
        base.fork([e,e])
    with pytest.raises(ValueError):
        base.compile([[]]*65)
    fam=base.compile([[]]*63+[[e]],score)
    assert fam.states(1<<63).tobytes()==base.rerun([e]).states.tobytes()
    with pytest.raises(ValueError):
        fam.score(1<<64)
    with pytest.raises(ValueError):
        fam.states(-1)
