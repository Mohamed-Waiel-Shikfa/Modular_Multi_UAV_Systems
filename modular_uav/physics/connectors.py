"""Vectorised connector solve for small homogeneous assemblies.

Same Schur/compliance equations as the general sparse path. Topology and modal
shape interpolation are cached; moving geometry and the factorisation are
recomputed every tick. No pose tolerance or stale-force reuse is introduced.
"""
import numpy as np
from scipy.linalg import cho_factor, cho_solve
from scipy.spatial.transform import Rotation


class DenseConnectors:
    def __init__(self,system,key):
        self.key=key
        self.body=np.array([[system.sim.welds[n][0],system.sim.welds[n][1]] for n in key]).reshape(-1)
        anchors=[anchor for n in key for anchor in system._connector_anchors(n)]
        self.nodes=np.array([a[0] for a in anchors]);self.weights=np.array([a[1] for a in anchors])
        self.sign=np.tile([1.,-1.],len(key))
        self.relative_rotation=Rotation.from_quat(np.array([system.sim.welds[n][3] for n in key])).as_matrix()
        model=system.groups[0][1].model
        self.translation=np.einsum('en,encm->ecm',self.weights,model.translation[self.nodes])
        self.rotation=np.einsum('en,encm->ecm',self.weights,model.rotation[self.nodes])
        modes=len(model.omega);rows=6*len(key);bodies=len(system.types)
        self.rows=np.repeat(np.arange(len(key)),2)[:,None,None]*6+np.arange(6)[None,:,None]
        self.cols=self.body[:,None,None]*6+np.arange(6)[None,None,:]
        self.mode_cols=self.body[:,None,None]*modes+np.arange(modes)[None,None,:]
        self.jacobian=np.zeros((rows,6*bodies));self.jac_inverse=np.zeros_like(self.jacobian)
        self.modal=np.zeros((rows,modes*bodies))
        self.identity=np.eye(rows)

    def apply(self,s):
        body,sign=self.body,self.sign
        state=s.groups[0][1];model=state.model
        points=np.einsum('en,enc->ec',self.weights,s.points[body[:,None],self.nodes])
        velocity=np.einsum('en,enc->ec',self.weights,s.velocities[body[:,None],self.nodes])
        rotation=s.R[body]
        shape_t=rotation @ self.translation;shape_r=rotation @ self.rotation
        shape=np.concatenate([shape_t,shape_r],axis=1)*sign[:,None,None]
        r=points-s.pos[body]
        cross=np.zeros((len(body),3,3));cross[:,0,1]=-r[:,2];cross[:,0,2]=r[:,1]
        cross[:,1,0]=r[:,2];cross[:,1,2]=-r[:,0];cross[:,2,0]=-r[:,1];cross[:,2,1]=r[:,0]
        jac=np.zeros((len(body),6,6));jac[:,:3,:3]=np.eye(3);jac[:,:3,3:]=-cross;jac[:,3:,3:]=np.eye(3)
        jac*=sign[:,None,None]
        inverse=np.zeros_like(jac);inverse[:,:3,:3]=np.eye(3)/s.mass[body,None,None]
        inverse[:,3:,3:]=rotation @ s.inverse_inertia[body] @ np.swapaxes(rotation,1,2)
        jh=jac @ inverse
        coupling=np.concatenate([rotation @ model.coupling[:3],rotation @ model.coupling[3:]],axis=1)
        phi=(shape-jh @ coupling)/model.omega
        self.jacobian[self.rows,self.cols]=jac
        self.jac_inverse[self.rows,self.cols]=jh
        self.modal[self.rows,self.mode_cols]=phi
        response=s.dt*s.dt*(self.jac_inverse @ self.jacobian.T)+self.modal @ self.modal.T
        local_response=(jh @ np.swapaxes(jac,1,2)).reshape(-1,2,6,6).sum(1)
        inv_t=np.trace(local_response[:,:3,:3],axis1=1,axis2=2)/3
        inv_r=np.trace(local_response[:,3:,3:],axis1=1,axis2=2)/3
        k=np.tile(np.r_[np.full(3,s.cfg.elastic_dock_stiffness),np.full(3,s.cfg.elastic_dock_angular_stiffness)],len(self.key))
        damping=np.repeat(np.column_stack([2*np.sqrt(s.cfg.elastic_dock_stiffness/inv_t),
                           2*np.sqrt(s.cfg.elastic_dock_angular_stiffness/inv_r)]),3,axis=1).reshape(-1)
        desired=s.R[body[::2]] @ self.relative_rotation
        angular=np.einsum('eij,ej->ei',desired,Rotation.from_matrix(np.swapaxes(desired,1,2) @ s.R[body[1::2]]).as_rotvec())
        theta=np.einsum('eim,em->ei',shape_r,state.q[body])
        spin=s.omega[body]+np.einsum('eim,em->ei',shape_r,state.v[body])
        angular+=theta[1::2]-theta[::2]
        error=np.column_stack([points[1::2]-points[::2],angular]).reshape(-1)
        speed=np.column_stack([velocity[1::2]-velocity[::2],spin[1::2]-spin[::2]]).reshape(-1)
        scale=np.sqrt(k+damping/s.dt)
        matrix=self.identity+scale[:,None]*response*scale[None,:]
        loads=scale*cho_solve(cho_factor(matrix,check_finite=False),
                             (k*error+(k*s.dt+damping)*speed)/scale,check_finite=False)
        s.wrench+=(self.jacobian.T @ loads).reshape(-1,6)
        endpoints=np.repeat(loads.reshape(-1,6),2,axis=0)*sign[:,None]
        local=np.concatenate([np.einsum('eji,ej->ei',rotation,endpoints[:,:3]),
                              np.einsum('eji,ej->ei',rotation,endpoints[:,3:])],axis=1)
        np.add.at(s.loads,(body[:,None],self.nodes),self.weights[:,:,None]*local[:,None,:])
