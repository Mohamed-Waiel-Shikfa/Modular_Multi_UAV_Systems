"""Shared elastic/contact/CFD coupling, independent of the rigid-body engine.

The engines integrate the aggregate module pose and ideal rotor thrust. This
layer integrates cage modes, applies subgrid drag and compliant contact/docking
loads, and returns the modal inertia reaction. CFD receives exactly the opposite
aerodynamic forces. All world/body conversions happen at this boundary.
"""
import numpy as np
from scipy.sparse import coo_matrix, diags, eye
from scipy.sparse.linalg import spsolve
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from modular_uav.config.loader import effects
from modular_uav.physics.elastic import BeamModel
from modular_uav.physics.flow import LocalFlow


def closest_segments(a, b):
    """Closest points/parameters for all pairs of two sets of finite segments."""
    a0, a1 = a[:, 0, None], a[:, 1, None]
    b0, b1 = b[None, :, 0], b[None, :, 1]
    u, v, w = a1-a0, b1-b0, a0-b0
    aa, bb, cc = (u*u).sum(-1), (u*v).sum(-1), (v*v).sum(-1)
    dd, ee = (u*w).sum(-1), (v*w).sum(-1)
    den = aa*cc-bb*bb
    s = np.clip(np.divide(bb*ee-cc*dd, den, out=np.zeros_like(den), where=den>1e-20), 0, 1)
    t = np.clip((bb*s+ee)/cc, 0, 1)
    s = np.clip((bb*t-dd)/aa, 0, 1)
    return a0+s[..., None]*u, b0+t[..., None]*v, s, t


class CoupledPhysics:
    def __init__(self, sim, cfg, no_contact):
        self.sim, self.cfg, self.dt = sim, cfg, sim.env._physics_dt
        self.types = [sim.mtypes[k] for k in sim.kinds]
        self.drones = [sim.drone(i) for i in range(len(self.types))]
        self.inertia = np.array([t.J for t in self.types])
        self.inverse_inertia = np.linalg.inv(self.inertia)
        self.mass = np.array([t.mass for t in self.types])
        self.rotor_offsets = np.array([np.column_stack([d.ROTORS,np.zeros(4)]) for d in self.drones])
        self.kf = np.array([d.KF for d in self.drones])
        self.km = np.array([d.KM for d in self.drones])
        self.prop_radius=np.array([d.PROP_RADIUS for d in self.drones])
        self.scales=np.array([t.scale for t in self.types])
        # World missions namespace kinds as (mission, kind) tuples. NumPy
        # equality would broadcast/flatten those into incorrect module ids.
        type_groups = {k: np.array([i for i,value in enumerate(sim.kinds) if value == k])
                       for k in sorted(set(sim.kinds))}
        self.geometry_groups = list(type_groups.values())
        self.radii = np.array([max(t.radius, np.linalg.norm(t.vertices,axis=1).max() if len(t.vertices) else 0.) for t in self.types])
        self.elastic = cfg.structure == 'elastic'
        self.flow = LocalFlow(cfg) if cfg.aero == 'navier_stokes' else None
        self.analytic = cfg.aero == "analytic"
        self.rod_drag = ((not self.analytic or "body_drag" in effects(cfg, "aero_effects"))
                         and (cfg.aero != "none" or cfg.wind != "off"))
        self.wind_delta = cfg.aero in ("none", "upstream", "regularised") and not self.elastic
        self.frame_area = np.asarray(cfg.drag_frame_area) * self.scales[:, None] ** 2
        self.excluded = {tuple(sorted(pair)) for pair in no_contact}
        self.active_docks = set()
        self.groups, self.membership = [], {}
        if self.elastic:
            for kind,ids in type_groups.items():
                if not sim.mtypes[kind].rods:
                    continue
                model = BeamModel(sim.mtypes[kind], cfg)
                state = model.state(len(ids))
                self.groups.append((ids, state))
                for local, i in enumerate(ids):
                    self.membership[i] = state, local
        self.rest, self.edges = [], []
        for i, t in enumerate(self.types):
            if i in self.membership:
                m = self.membership[i][0].model
                self.rest.append(m.nodes); self.edges.append(m.segments)
            else:
                self.rest.append(np.array(t.rods).reshape(-1, 3))
                self.edges.append(np.arange(2*len(t.rods)).reshape(-1, 2))
        self.wrench = np.zeros((len(self.types), 6))
        self.aero_force = np.zeros((len(self.types), 3))
        self.diagnostics = {}
        self._dock_anchors = {}
        self._dense_connectors = None
        self._dense_enabled = len(self.geometry_groups)==1 and len(self.groups)==1

    def snap(self, which=None):
        self.active_docks.update(range(len(self.sim.welds)) if which is None else which)

    def reset(self):
        self.active_docks.clear(); self._dock_anchors.clear()
        for _, state in self.groups:
            state.q[:] = 0; state.v[:] = 0
        if self.flow:
            self.flow.close()
            self.flow = LocalFlow(self.cfg)
        self.wrench[:] = 0
        self.diagnostics.clear()

    def close(self):
        if self.flow:self.flow.close()

    def _anchor(self, i, edge, t):
        ids = self.edges[i][edge]
        return ids, np.array([1-t, t])

    def _point(self, i, anchor):
        ids, weights = anchor
        return weights @ self.points[i][ids], weights @ self.velocities[i][ids]

    def _load(self, i, anchor, force, moment=None):
        ids, weights = anchor
        point, _ = self._point(i, anchor)
        self.wrench[i, :3] += force
        self.wrench[i, 3:] += np.cross(point-self.pos[i], force)
        self.loads[i][ids, :3] += weights[:, None]*(force @ self.R[i])
        if moment is not None:
            self.wrench[i, 3:] += moment
            self.loads[i][ids, 3:] += weights[:, None]*(moment @ self.R[i])

    def _inverse_mass(self, i, point, direction):
        r = (point-self.pos[i]) @ self.R[i]
        torque = np.cross(r, direction @ self.R[i])
        return 1/self.mass[i] + torque @ self.inverse_inertia[i] @ torque

    def _compliance(self, i, anchor, direction, angular=False):
        if i not in self.membership:
            return 0.
        state, _ = self.membership[i]
        ids, weights = anchor
        shape = state.model.rotation if angular else state.model.translation
        phi = np.einsum('n,ncm,c->m', weights, shape[ids], direction @ self.R[i])
        # Static modal compliance for the implicit contact regularisation.
        return float(np.sum((phi/state.model.omega)**2))

    def _contact(self, i, ai, j, aj, depth, normal):
        self.contacts.append((i, ai, j, aj, depth, normal))

    def _solve_contacts(self):
        """Solve each contact island together, including modal compliance.

        Independent penalty forces at eight ground nodes can inject energy by
        each stopping the entire module. The shared Delassus matrix accounts
        for every contact acting on the same mass/inertia and cage modes.
        """
        c, dt = self.cfg, self.dt
        parent = np.arange(len(self.types))
        def root(i):
            while i != parent[i]:
                parent[i] = parent[parent[i]]; i = parent[i]
            return i
        for i,_,j,_,_,_ in self.contacts:
            if j is not None:
                parent[root(j)] = root(i)
        islands = {}
        for contact in self.contacts:
            islands.setdefault(root(contact[0]),[]).append(contact)
        for contacts in islands.values():
            count = len(contacts)
            response = np.zeros((count,count))
            jacobians, modal, relatives = {}, {}, []
            for row,(i,ai,j,aj,depth,normal) in enumerate(contacts):
                _,vi = self._point(i,ai)
                _,vj = self._point(j,aj) if j is not None else (None,np.zeros(3))
                relatives.append(vi-vj)
                for sign,idx,anchor in ((1,i,ai),(-1,j,aj)):
                    if idx is None:
                        continue
                    point,_ = self._point(idx,anchor)
                    direction = sign*normal @ self.R[idx]
                    torque = np.cross((point-self.pos[idx]) @ self.R[idx],direction)
                    jacobian = np.r_[direction,torque]
                    jacobians.setdefault(idx,np.zeros((count,6)))[row] = jacobian
                    if idx in self.membership:
                        state,_ = self.membership[idx]; model = state.model
                        ids,weights = anchor
                        phi = np.einsum('n,ncm,c->m',weights,model.translation[ids],direction)
                        phi -= jacobian @ model.Hinv @ model.coupling
                        modal.setdefault(idx,np.zeros((count,len(phi))))[row] = phi/model.omega
            for idx,jacobian in jacobians.items():
                inverse = np.zeros((6,6)); inverse[:3,:3] = np.eye(3)/self.mass[idx]
                inverse[3:,3:] = self.inverse_inertia[idx]
                response += dt*dt*(jacobian @ inverse @ jacobian.T)
            for phi in modal.values():
                response += phi @ phi.T
            k,damp = c.elastic_contact_stiffness,c.elastic_contact_damping
            matrix = np.eye(count)+(k+damp/dt)*response
            rhs = k*np.array([x[4] for x in contacts])-(k*dt+damp)*np.einsum(
                'ij,ij->i',relatives,np.array([x[5] for x in contacts]))
            # Projected Gauss-Seidel for the normal complementarity problem.
            force = np.zeros(count)
            for _ in range(80):
                before = force.copy()
                for row in range(count):
                    force[row] = max(0.,force[row]+(rhs[row]-matrix[row]@force)/matrix[row,row])
                if np.max(np.abs(force-before)) < 1e-9:
                    break
            for row,(i,ai,j,aj,depth,normal) in enumerate(contacts):
                rel = relatives[row]
                tangent = rel-(rel @ normal)*normal
                speed = np.linalg.norm(tangent)
                # Distributed friction shares the island's translational mass.
                inv = (1/self.mass[i]+(1/self.mass[j] if j is not None else 0))*count
                f = force[row]*normal-tangent/max(speed,1e-15)*min(c.elastic_contact_friction*force[row],speed/(dt*inv))
                self._load(i,ai,f)
                if j is not None:
                    self._load(j,aj,-f)

    def _contacts(self):
        self.contacts = []
        # Ground contact uses every beam endpoint and midpoint, with rod radius.
        for i, points in enumerate(self.points):
            for n in np.flatnonzero(points[:, 2] < self.types[i].rod_radius):
                self._contact(i, (np.array([n]), np.ones(1)), None, None,
                              self.types[i].rod_radius-points[n, 2], np.array([0., 0., 1.]))
        reach = np.array([np.linalg.norm(p-x, axis=1).max() if len(p) else 0.
                          for p,x in zip(self.points, self.pos)])
        margin = max(t.rod_radius for t in self.types)
        bounds = [(p.min(0)-t.rod_radius,p.max(0)+t.rod_radius) if len(p) else (x,x)
                  for p,t,x in zip(self.points,self.types,self.pos)]
        # A weld pair excluded by module_collisions (its rods coincide once docked) has no rod contact; before it
        # docks, its shared face is a plane the two cages cannot cross (_face_contact). A snap can be missed, and
        # with no contact at all the approaching neighbours used to slide through each other.
        docked = {m for n in self.active_docks for m in self.sim.welds[n][:2]}
        for i, j in cKDTree(self.pos).query_pairs(2*(reach.max()+margin)):
            if not len(self.edges[i]) or not len(self.edges[j]):
                continue
            if (i,j) in self.excluded:
                if not (i in docked and j in docked):
                    self._face_contact(i, j)
                continue
            if np.linalg.norm(self.pos[i]-self.pos[j]) > reach[i]+reach[j]+2*margin:
                continue
            if np.any(bounds[i][0]>bounds[j][1]) or np.any(bounds[j][0]>bounds[i][1]):
                continue
            a,b,s,t = closest_segments(self.points[i][self.edges[i]], self.points[j][self.edges[j]])
            delta = a-b; dist = np.linalg.norm(delta, axis=-1)
            radius = self.types[i].rod_radius+self.types[j].rod_radius
            for ei,ej in np.argwhere(dist < radius):
                normal = delta[ei,ej]/dist[ei,ej] if dist[ei,ej]>1e-12 else self.pos[i]-self.pos[j]
                if np.linalg.norm(normal)<1e-12:
                    normal = np.array([0.,0.,1.])
                normal = normal / np.linalg.norm(normal)
                self._contact(i, self._anchor(i,ei,s[ei,ej]), j, self._anchor(j,ej,t[ei,ej]),
                              radius-dist[ei,ej], normal)
        if not self.active_docks:
            self._solve_contacts()

    def _docks(self):
        """Implicit shared connector solve; each module can carry many latches.

        Sparse assembly keeps the graph's local coupling, rather than solving
        each latch as though it were the only constraint acting on the module.
        """
        c,dt = self.cfg,self.dt
        if self._dense_enabled and self.active_docks and not self.contacts and len(self.active_docks)*6<=128:
            from modular_uav.physics.connectors import DenseConnectors
            key=tuple(sorted(self.active_docks))
            if self._dense_connectors is None or self._dense_connectors.key!=key:
                self._dense_connectors=DenseConnectors(self,key)
            self._dense_connectors.apply(self)
            return
        connectors,blocks,modal = [],{},{}
        errors,relative,stiffness,damping = [],[],[],[]
        for n in sorted(self.active_docks):
            i,j,offset,quat = self.sim.welds[n]
            ai,aj = self._connector_anchors(n)
            pi,vi = self._point(i,ai); pj,vj = self._point(j,aj)
            desired = self.R[i] @ Rotation.from_quat(quat).as_matrix()
            error = desired @ Rotation.from_matrix(desired.T @ self.R[j]).as_rotvec()
            angular_velocity = self.omega[j]-self.omega[i]
            for sign,idx,anchor in ((-1,i,ai),(1,j,aj)):
                if idx in self.membership:
                    state,row = self.membership[idx]
                    ids,weights = anchor
                    shape = np.einsum('n,ncm->cm',weights,state.model.rotation[ids])
                    error += sign*(self.R[idx] @ shape @ state.q[row])
                    angular_velocity += sign*(self.R[idx] @ shape @ state.v[row])
            index = len(connectors)
            connectors.append((i,ai,j,aj))
            errors.extend(np.r_[pj-pi,error])
            relative.extend(np.r_[vj-vi,angular_velocity])
            inv_linear,inv_angular = 0.,0.
            for sign,idx,anchor in ((1,i,ai),(-1,j,aj)):
                point,_ = self._point(idx,anchor)
                r = point-self.pos[idx]
                cross = np.array([[0,-r[2],r[1]],[r[2],0,-r[0]],[-r[1],r[0],0]])
                jac = np.zeros((6,6)); jac[:3,:3] = np.eye(3)
                jac[:3,3:] = -cross; jac[3:,3:] = np.eye(3)
                jac *= sign
                inverse = np.zeros((6,6)); inverse[:3,:3] = np.eye(3)/self.mass[idx]
                inverse[3:,3:] = self.R[idx] @ self.inverse_inertia[idx] @ self.R[idx].T
                local_response = jac @ inverse @ jac.T
                inv_linear += np.trace(local_response[:3,:3])/3
                inv_angular += np.trace(local_response[3:,3:])/3
                rows = np.arange(6*index,6*index+6)
                blocks.setdefault(idx,[]).append((rows,jac,inverse))
                if idx in self.membership:
                    state,_ = self.membership[idx]; model = state.model
                    ids,weights = anchor
                    shape = np.vstack([self.R[idx] @ np.einsum('n,ncm->cm',weights,m[ids])
                                      for m in (model.translation,model.rotation)])*sign
                    rotation = np.zeros((6,6)); rotation[:3,:3] = self.R[idx]; rotation[3:,3:] = self.R[idx]
                    shape -= jac @ inverse @ rotation @ model.coupling
                    modal.setdefault(idx,[]).append(shape/model.omega)
            stiffness.extend([c.elastic_dock_stiffness]*3+[c.elastic_dock_angular_stiffness]*3)
            damping.extend([2*np.sqrt(c.elastic_dock_stiffness/inv_linear)]*3+
                           [2*np.sqrt(c.elastic_dock_angular_stiffness/inv_angular)]*3)
        if not connectors:
            return
        contact_start = 6*len(connectors)
        for row,(i,ai,j,aj,depth,normal) in enumerate(self.contacts):
            _,vi = self._point(i,ai)
            _,vj = self._point(j,aj) if j is not None else (None,np.zeros(3))
            errors.append(depth); relative.append((vj-vi) @ normal)
            stiffness.append(c.elastic_contact_stiffness); damping.append(c.elastic_contact_damping)
            for sign,idx,anchor in ((1,i,ai),(-1,j,aj)):
                if idx is None:
                    continue
                point,_ = self._point(idx,anchor)
                direction = sign*normal
                jac = np.r_[direction,np.cross(point-self.pos[idx],direction)][None]
                inverse = np.zeros((6,6)); inverse[:3,:3] = np.eye(3)/self.mass[idx]
                inverse[3:,3:] = self.R[idx] @ self.inverse_inertia[idx] @ self.R[idx].T
                indices = np.array([contact_start+row])
                blocks.setdefault(idx,[]).append((indices,jac,inverse))
                if idx in self.membership:
                    state,_ = self.membership[idx]; model = state.model
                    ids,weights = anchor
                    shape = direction @ self.R[idx] @ np.einsum('n,ncm->cm',weights,model.translation[ids])
                    rotation = np.zeros((6,6)); rotation[:3,:3] = self.R[idx]; rotation[3:,3:] = self.R[idx]
                    shape = shape[None]-jac @ inverse @ rotation @ model.coupling
                    modal.setdefault(idx,[]).append(shape/model.omega)
        rows,cols,values = [],[],[]
        for idx,items in blocks.items():
            indices = np.concatenate([item[0] for item in items])
            jac = np.vstack([item[1] for item in items])
            response = dt*dt*(jac @ items[0][2] @ jac.T)
            if idx in modal:
                shape = np.vstack(modal[idx]); response += shape @ shape.T
            rows.extend(np.repeat(indices,len(indices)))
            cols.extend(np.tile(indices,len(indices)))
            values.extend(response.reshape(-1))
        size = contact_start+len(self.contacts)
        response = coo_matrix((values,(rows,cols)),shape=(size,size)).tocsr()
        k,damp = np.asarray(stiffness),np.asarray(damping)
        scale = np.sqrt(k+damp/dt)
        matrix = eye(size,format='csr')+diags(scale) @ response @ diags(scale)
        rhs = k*np.asarray(errors)+(k*dt+damp)*np.asarray(relative)
        # Connector forces are bilateral; contact normals are nonnegative.
        active = np.ones(size,dtype=bool)
        contact = np.arange(size)>=contact_start
        target = rhs/scale
        solution = np.zeros(size)
        for _ in range(100):
            solution[:] = 0
            solution[active] = spsolve(matrix[active][:,active],target[active])
            negative = active & contact & (solution < -1e-10)
            if negative.any():
                active[negative] = False
                continue
            residual = target-matrix @ solution
            candidates = (~active)&(residual>1e-9)
            if candidates.any():
                active[np.argmax(np.where(candidates,residual,-np.inf))] = True
                continue
            break
        else:
            raise RuntimeError('coupled docking/contact complementarity solve did not converge')
        loads = scale*solution
        for row,(i,ai,j,aj) in enumerate(connectors):
            force,torque = loads[6*row:6*row+3],loads[6*row+3:6*row+6]
            self._load(i,ai,force,torque); self._load(j,aj,-force,-torque)
        for row,(i,ai,j,aj,depth,normal) in enumerate(self.contacts):
            magnitude = max(0.,loads[contact_start+row])
            _,vi = self._point(i,ai)
            _,vj = self._point(j,aj) if j is not None else (None,np.zeros(3))
            tangent = vi-vj; tangent -= (tangent @ normal)*normal
            speed = np.linalg.norm(tangent)
            inv = (1/self.mass[i]+(1/self.mass[j] if j is not None else 0))*len(self.contacts)
            force = magnitude*normal-tangent/max(speed,1e-15)*min(c.elastic_contact_friction*magnitude,speed/(dt*inv))
            self._load(i,ai,force)
            if j is not None:
                self._load(j,aj,-force)

    def _face_contact(self, i, j):
        """Undocked weld pair (i, j): the docked face is a plane. With n the unit offset of j in i's frame, a
        penetration of r.n below |offset| (less 0.5 mm) while the two cages overlap
        sideways (|r - (r.n) n| < |offset|) pushes them apart along n, at the connector's anchor points."""
        for k, (a, b, offset, _) in enumerate(self.sim.welds):
            if {a, b} != {i, j}:
                continue
            offset = np.asarray(offset, float)
            span = np.linalg.norm(offset)
            n = offset / span
            r = self.R[a].T @ (self.pos[b] - self.pos[a])
            along = r @ n
            depth = span - 0.0005 - along
            if depth > 0 and np.linalg.norm(r - along * n) < span:
                anchor_a, anchor_b = self._connector_anchors(k)
                self._contact(a, anchor_a, b, anchor_b, depth, -(self.R[a] @ n))
            return

    def _connector_anchors(self,n):
        if n not in self._dock_anchors:
            i,j,offset,quat=self.sim.welds[n]
            q=Rotation.from_quat(quat).as_matrix()
            a=self.rest[i][self.edges[i]];b=self.rest[j][self.edges[j]] @ q.T+offset
            pa,pb,s,t=closest_segments(a,b)
            ei,ej=np.unravel_index(np.argmin(np.linalg.norm(pa-pb,axis=-1)),s.shape)
            self._dock_anchors[n]=self._anchor(i,ei,s[ei,ej]),self._anchor(j,ej,t[ei,ej])
        return self._dock_anchors[n]

    def velocity_at(self, points, t=None):
        return self.flow.sample(points)

    def _frame_drag(self, relative):
        projected = np.abs(np.einsum("nji,nj->ni", self.R, relative))
        return (0.5 * self.cfg.air_density * self.cfg.drag_frame_cd
                * (self.frame_area * projected).sum(axis=1)[:, None] * relative)

    def prepare(self, rpm, realism=None):
        self.pos, velocity, self.R, body_omega = self.sim.true_states()
        wind = realism.wind if realism is not None else None
        analytic = realism.aero if realism is not None else None
        self.omega = np.einsum('nij,nj->ni',self.R,body_omega)
        self.points, self.velocities, self.loads = [], [], []
        reconstructed = {id(state): (state.positions(), state.velocities()) for _, state in self.groups}
        for i,rest in enumerate(self.rest) if len(self.geometry_groups)>1 else ():
            local, flex_v = rest, np.zeros_like(rest)
            if i in self.membership:
                state,row = self.membership[i]
                local = reconstructed[id(state)][0][row]; flex_v = reconstructed[id(state)][1][row]
            r = local @ self.R[i].T
            self.points.append(self.pos[i]+r)
            self.velocities.append(velocity[i]+np.cross(self.omega[i],r)+flex_v @ self.R[i].T)
            self.loads.append(np.zeros((len(rest),6)))
        if len(self.geometry_groups)==1:
            if self.groups:
                local,flex_v=reconstructed[id(self.groups[0][1])]
            else:
                local=np.broadcast_to(self.rest[0],(len(self.types),*self.rest[0].shape));flex_v=np.zeros_like(local)
            r=np.einsum('bij,bnj->bni',self.R,local)
            self.points=self.pos[:,None]+r
            self.velocities=velocity[:,None]+np.cross(self.omega[:,None],r)+np.einsum('bij,bnj->bni',self.R,flex_v)
            self.loads=np.zeros((*local.shape[:2],6))
        self.wrench[:] = 0
        if self.flow:
            self.flow.configure(self.pos, self.R, self.radii, wind.u if wind is not None else None)
        sources,forces,widths,owners = [],[],[],[]
        rotor_wrench = np.zeros_like(self.wrench)
        thrusts = self.kf[:,None]*np.asarray(rpm)**2
        rotor_wrench[:,2] = thrusts.sum(1)
        rotor_wrench[:,3:] = np.cross(self.rotor_offsets,
            np.stack([np.zeros_like(thrusts),np.zeros_like(thrusts),thrusts],axis=-1)).sum(1)
        rotor_wrench[:,5] += self.km * (np.asarray(rpm)**2 @ np.array([-1,1,-1,1]))
        if self.flow:
            if realism is None:
                points = self.pos[:, None] + np.einsum("bij,bkj->bki", self.R, self.rotor_offsets)
                axes = np.broadcast_to(self.R[:, None, :, 2], points.shape)
                yaw = self.km[:, None] * np.asarray(rpm) ** 2 * np.array([-1, 1, -1, 1])
            else:
                viz = realism.viz
                points, axes, thrusts, yaw = (viz[key] for key in ("rotor_pos", "axes", "thrust", "yaw"))
            rad = self.prop_radius[:, None]
            outer = axes[..., None] * axes[..., None, :]
            covariance = ((rad / 2)[..., None, None] ** 2 * (np.eye(3) - outer)
                          + np.maximum(self.cfg.ns_spacing / 2, rad / 5)[..., None, None] ** 2 * outer)
            covariance = covariance.reshape(-1, 3, 3)
            rotor_owners = np.repeat(np.arange(len(self.types)), 4)
            sources.append(points.reshape(-1, 3))
            forces.append((-thrusts[..., None] * axes).reshape(-1, 3))
            widths.append(covariance)
            owners.append(rotor_owners)

            # A force couple in each disk plane transfers the opposite reaction torque to the air.
            x = self.R[:, None, :, 0]
            arm_direction = x - np.sum(x * axes, axis=-1, keepdims=True) * axes
            arm_direction /= np.linalg.norm(arm_direction, axis=-1, keepdims=True)
            tangent = np.cross(axes, arm_direction)
            arm = rad[..., None] / 2
            for sign in (-1, 1):
                sources.append((points + sign * arm * arm_direction).reshape(-1, 3))
                forces.append((-sign * yaw[..., None] / (2 * arm) * tangent).reshape(-1, 3))
                widths.append(covariance)
                owners.append(rotor_owners)
            f = self._frame_drag(self.flow.sample(self.pos) - velocity)
            self.wrench[:, :3] += f
            sources.append(self.pos)
            forces.append(-f)
            owners.append(np.arange(len(self.types)))
            widths.append(np.eye(3) * np.maximum(.015 * self.scales, self.cfg.ns_spacing / 2)[:, None, None] ** 2)
        elif wind is not None:
            # Add the ambient-wind contribution to the legacy or thrust-only force path.
            self.wrench[:, :3] += self._frame_drag(wind.u - velocity) - self._frame_drag(-velocity)
        for ids in self.geometry_groups:
            first = ids[0]; t = self.types[first]
            if not self.rod_drag or not len(self.edges[first]):
                continue
            # Midpoint quadrature on each half-beam; crossflow cylinder drag.
            edges = self.edges[first]
            points = np.array([self.points[i] for i in ids])[:,edges]
            p = points.mean(2)
            v = np.array([self.velocities[i] for i in ids])[:,edges].mean(2)
            segment = points[:,:,1]-points[:,:,0]
            lengths = np.linalg.norm(segment,axis=2); axes = segment/lengths[:,:,None]
            samples = p.reshape(-1, 3)
            if self.flow:
                air = self.flow.sample(samples).reshape(p.shape)
            elif analytic is not None:
                air = analytic.velocity_at(samples, realism.kin.t).reshape(p.shape)
            elif wind is not None:
                air = wind.at(samples).reshape(p.shape)
            else:
                air = 0

            def rod_force(relative):
                normal = relative - (relative * axes).sum(2)[:, :, None] * axes
                return (.5 * self.cfg.air_density * self.cfg.drag_rod_cd * (2 * t.rod_radius * lengths)[:, :, None]
                        * np.linalg.norm(normal, axis=2)[:, :, None] * normal)

            f = rod_force(air - v)
            if self.wind_delta:
                f -= rod_force(-v)
            self.wrench[ids,:3] += f.sum(1)
            self.wrench[ids,3:] += np.cross(p-self.pos[ids,None],f).sum(1)
            local_f = .5*np.einsum('bni,bij->bnj',f,self.R[ids])
            for row,i in enumerate(ids):
                np.add.at(self.loads[i][:,:3],edges[:,0],local_f[row])
                np.add.at(self.loads[i][:,:3],edges[:,1],local_f[row])
            if self.flow:
                sources.append(p.reshape(-1,3));forces.append(-f.reshape(-1,3))
                widths.append(np.broadcast_to(np.eye(3)*(self.cfg.ns_spacing/2)**2,(p.shape[0]*p.shape[1],3,3)))
                owners.append(np.repeat(ids,p.shape[1]))
        self.aero_force[:] = self.wrench[:, :3]
        if self.elastic:
            self._contacts(); self._docks()
            for ids,state in self.groups:
                local_wrench = np.concatenate([
                    np.einsum('ni,nij->nj',self.wrench[ids,:3],self.R[ids]),
                    np.einsum('ni,nij->nj',self.wrench[ids,3:],self.R[ids])],axis=1)
                if realism is None:
                    ext = local_wrench + rotor_wrench[ids]
                else:
                    explicit = realism.wrench[ids].reshape(-1, 2, 3)
                    ext = local_wrench + np.einsum("nki,nij->nkj", explicit, self.R[ids]).reshape(-1, 6)
                ext[:,3:] -= np.cross(body_omega[ids],np.einsum('nij,nj->ni',self.inertia[ids],body_omega[ids]))
                loads = np.array([self.loads[i] for i in ids])
                local,local_v = reconstructed[id(state)]
                spin = body_omega[ids,None]
                # Rotating-frame centrifugal and translational Coriolis loads.
                fictitious = np.zeros_like(loads)
                fictitious[:,:,:3] = -np.cross(spin,np.cross(spin,local))-2*np.cross(spin,local_v)
                loads += (fictitious.reshape(len(ids),-1) @ state.model.M).reshape(loads.shape)
                recoil = state.advance(loads, ext, self.dt,
                                       implicit=bool(self.active_docks or self.contacts))
                self.wrench[ids,:3] += np.einsum('nij,nj->ni',self.R[ids],recoil[:,:3])
                self.wrench[ids,3:] += np.einsum('nij,nj->ni',self.R[ids],recoil[:,3:])
            self.diagnostics['max_deformation_m'] = max(
                (float(np.linalg.norm(state.positions()-state.model.nodes,axis=2).max()) for _,state in self.groups),default=0.)
        if self.flow:
            self.flow.advance(self.dt,np.concatenate(sources),np.concatenate(forces),np.concatenate(widths),np.concatenate(owners))
            self.diagnostics.update(self.flow.diagnostics)
        if not np.isfinite(self.wrench).all():
            raise RuntimeError('nonfinite coupled physics wrench')
