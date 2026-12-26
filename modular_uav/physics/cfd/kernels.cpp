// MIT. The equations of the flow solver (flow.py), written once for two compilers: g++ builds this file for the
// processor (native.py), CUDA's compiler builds it for an NVIDIA graphics card (cuda.py). Double precision on both.
// No fast-math: retain IEEE finite checks and the reference boundary conditions.
//
// A kernel gives the body of its loop to each(), largest() or total(). The processor runs the body for every cell.
// On the graphics card every thread runs the whole kernel, for the one cell that is its own. largest() raises *out
// and total() adds to it, so the caller sets *out to 0 first.
#ifdef __CUDACC__
#define KERNEL extern "C" __global__ void
#define FN __device__ inline
#define BLOCK 256                       // threads that reduce a value together; cuda.py launches blocks of this size

template<class Body> FN void each(const int *n,int,const Body &body) {
    int at=blockIdx.x*BLOCK+threadIdx.x;
    if(at<n[0]*n[1]*n[2])body(at/(n[1]*n[2]),at/n[2]%n[1],at%n[2]);
}
template<class Body,class Merge> FN double over_block(const int *n,const Body &body,const Merge &merge) {
    static __shared__ double slot[BLOCK];
    double value=0;each(n,1,[&](int i,int j,int k){value=body(i,j,k);});
    __syncthreads();slot[threadIdx.x]=value;
    for(int half=BLOCK/2;half;half/=2){
        __syncthreads();if(threadIdx.x<half)slot[threadIdx.x]=merge(slot[threadIdx.x],slot[threadIdx.x+half]);}
    __syncthreads();return slot[0];
}
// Doubles that are not negative sort like their bits, so the integer maximum serves them.
template<class Body> FN void largest(const int *n,int,double *out,const Body &body) {
    double value=over_block(n,body,[](double a,double b){return a<b?b:a;});
    if(threadIdx.x==0)atomicMax((unsigned long long*)out,(unsigned long long)__double_as_longlong(value));
}
template<class Body> FN void total(const int *n,int,double *out,const Body &body) {
    double value=over_block(n,body,[](double a,double b){return a+b;});
    if(threadIdx.x==0)atomicAdd(out,value);
}
template<class Body> FN void each_source(int count,int,const Body &body) {
    int at=blockIdx.x*BLOCK+threadIdx.x;
    if(at<3*count)body(at%3,at/3,at);
}
FN void add(double &to,double value) {atomicAdd(&to,value);}

#else
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <omp.h>
#define KERNEL extern "C" void
#define FN inline

// Each thread has its own copy of the body (firstprivate), so the compiler knows that no array overlaps its constants.
template<class Body> FN void each(const int *n,int workers,Body body) {
    const int nx=n[0],ny=n[1],nz=n[2];
    #pragma omp parallel for num_threads(workers) collapse(2) firstprivate(body) schedule(static)
    for(int i=0;i<nx;++i)for(int j=0;j<ny;++j) {
        #pragma omp simd
        for(int k=0;k<nz;++k)body(i,j,k);
    }
}
template<class Body> FN void largest(const int *n,int workers,double *out,Body body) {
    const int nx=n[0],ny=n[1],nz=n[2];double best=*out;
    #pragma omp parallel for num_threads(workers) collapse(2) reduction(max:best) firstprivate(body) schedule(static)
    for(int i=0;i<nx;++i)for(int j=0;j<ny;++j) {
        #pragma omp simd reduction(max:best)
        for(int k=0;k<nz;++k)best=std::max(best,body(i,j,k));
    }
    *out=best;
}
// No private copy here: it lets the compiler add in another order, which changes the last digit.
template<class Body> FN void total(const int *n,int workers,double *out,Body body) {
    const int nx=n[0],ny=n[1],nz=n[2];double sum=0;
    #pragma omp parallel for num_threads(workers) collapse(2) reduction(+:sum) schedule(static)
    for(int i=0;i<nx;++i)for(int j=0;j<ny;++j) {
        #pragma omp simd reduction(+:sum)
        for(int k=0;k<nz;++k)sum+=body(i,j,k);
    }
    *out+=sum;
}
// One thread per velocity component, so that sources add up in their order and the sum does not depend on `workers`.
template<class Body> FN void each_source(int count,int workers,Body body) {
    #pragma omp parallel for num_threads(std::min(workers,3)) schedule(static)
    for(int axis=0;axis<3;++axis)for(int source=0;source<count;++source)body(axis,source,axis);
}
FN void add(double &to,double value) {to+=value;}
#endif

template<class T> FN T within(T value,T low,T high) {return value<low?low:high<value?high:value;}

struct Field {
    double *p; int n[3];
    FN size_t index(int i,int j,int k) const { return (size_t(i)*n[1]+j)*n[2]+k; }
    FN double &at(int i,int j,int k) const { return p[index(i,j,k)]; }
    FN double read(int i,int j,int k,double outside) const {
        if ((unsigned)i>=(unsigned)n[0] || (unsigned)j>=(unsigned)n[1] || (unsigned)k>=(unsigned)n[2]) return outside;
        return p[index(i,j,k)];
    }
    FN double clamped(int i,int j,int k) const {
        return p[index(within(i,0,n[0]-1),within(j,0,n[1]-1),within(k,0,n[2]-1))];
    }
    FN double interpolate(double x,double y,double z,double outside,bool edge=false) const {
        if(edge){x=within(x,0.,double(n[0]-1));y=within(y,0.,double(n[1]-1));z=within(z,0.,double(n[2]-1));}
        if (x<=-1 || y<=-1 || z<=-1 || x>=n[0] || y>=n[1] || z>=n[2]) return outside;
        int i=int(floor(x)),j=int(floor(y)),k=int(floor(z));
        double a=x-i,b=y-j,c=z-k;
        if(i>=0 && j>=0 && k>=0 && i<n[0]-1 && j<n[1]-1 && k<n[2]-1) {
            const double *at=p+index(i,j,k);size_t sy=n[2],sx=size_t(n[1])*n[2];
            return (1-a)*((1-b)*((1-c)*at[0]+c*at[1])+b*((1-c)*at[sy]+c*at[sy+1]))
                +a*((1-b)*((1-c)*at[sx]+c*at[sx+1])+b*((1-c)*at[sx+sy]+c*at[sx+sy+1]));
        }
        double v000=read(i,j,k,outside),v001=read(i,j,k+1,outside);
        double v010=read(i,j+1,k,outside),v011=read(i,j+1,k+1,outside);
        double v100=read(i+1,j,k,outside),v101=read(i+1,j,k+1,outside);
        double v110=read(i+1,j+1,k,outside),v111=read(i+1,j+1,k+1,outside);
        return (1-a)*((1-b)*((1-c)*v000+c*v001)+b*((1-c)*v010+c*v011))
             + a*((1-b)*((1-c)*v100+c*v101)+b*((1-c)*v110+c*v111));
    }
};
struct Faces {                          // the three velocity components, or anything else that lives on the faces
    Field of[3];
    FN Faces(int nx,int ny,int nz,double *x,double *y,double *z)
        : of{{x,{nx+1,ny,nz}},{y,{nx,ny+1,nz}},{z,{nx,ny,nz+1}}} {}
    FN const Field &operator[](int axis) const { return of[axis]; }
    FN double outflow(int i,int j,int k) const {
        return of[0].at(i+1,j,k)-of[0].at(i,j,k)+of[1].at(i,j+1,k)-of[1].at(i,j,k)+of[2].at(i,j,k+1)-of[2].at(i,j,k);
    }
};

template<int Axis,int Component>
FN double cross_velocity(const Field &f,int i,int j,int k,bool edge,double ambient) {
    int at[3]={i,j,k},left[3]={i,j,k},right[3]={i,j,k},both[3]={i,j,k};
    --left[Axis];++right[Component];--both[Axis];++both[Component];
    if(at[Axis]>0 && at[Axis]<f.n[Axis] && at[Component]+1<f.n[Component]) {
        size_t stride[3]={size_t(f.n[1])*f.n[2],size_t(f.n[2]),1};
        const double *p=f.p+f.index(i,j,k);
        return .25*(p[-ptrdiff_t(stride[Axis])]+p[-ptrdiff_t(stride[Axis])+ptrdiff_t(stride[Component])]+p[0]+p[stride[Component]]);
    }
    return .25*(edge?(f.clamped(left[0],left[1],left[2])+f.clamped(both[0],both[1],both[2])+f.clamped(i,j,k)+f.clamped(right[0],right[1],right[2])):
                     (f.read(left[0],left[1],left[2],ambient)+f.read(both[0],both[1],both[2],ambient)+f.read(i,j,k,ambient)+f.read(right[0],right[1],right[2],ambient)));
}
template<int Axis>
FN void advect(const Faces &u,const Faces &out,double dt_h,double wx,double wy,double wz,bool edge,double *peak2,int workers) {
    largest(u[Axis].n,workers,peak2,[=](int i,int j,int k) {
        const Field &target=u[Axis];size_t at=target.index(i,j,k);
        double x=Axis==0?target.p[at]:cross_velocity<Axis,0>(u[0],i,j,k,edge,wx);
        double y=Axis==1?target.p[at]:cross_velocity<Axis,1>(u[1],i,j,k,edge,wy);
        double z=Axis==2?target.p[at]:cross_velocity<Axis,2>(u[2],i,j,k,edge,wz);
        out[Axis].p[at]=target.interpolate(i-x*dt_h,j-y*dt_h,k-z*dt_h,Axis==0?wx:Axis==1?wy:wz,edge);
        return x*x+y*y+z*z;
    });
}
// Carry the velocity along itself, u to a. peak2: the largest squared speed.
KERNEL mac_advect(int nx,int ny,int nz,double dt_over_h,double wx,double wy,double wz,double *ux,double *uy,double *uz,
                  double *ax,double *ay,double *az,double *peak2,int neumann,int workers) {
    const Faces u(nx,ny,nz,ux,uy,uz),out(nx,ny,nz,ax,ay,az);
    advect<0>(u,out,dt_over_h,wx,wy,wz,neumann,peak2,workers);
    advect<1>(u,out,dt_over_h,wx,wy,wz,neumann,peak2,workers);
    advect<2>(u,out,dt_over_h,wx,wy,wz,neumann,peak2,workers);
}
// Viscosity and the forces s on the air, a to u.
KERNEL mac_diffuse_force(int nx,int ny,int nz,double visc_dt_h2,double dt_rho,double *ax,double *ay,double *az,
                         double *sx,double *sy,double *sz,double *ux,double *uy,double *uz,int neumann,int workers) {
    const Faces a(nx,ny,nz,ax,ay,az),s(nx,ny,nz,sx,sy,sz),u(nx,ny,nz,ux,uy,uz);
    for(int axis=0;axis<3;++axis) {const Field f=a[axis],force=s[axis],out=u[axis];each(f.n,workers,[=](int i,int j,int k) {
        size_t n=f.index(i,j,k);
        int at[3]={i,j,k};if(neumann && (at[axis]==0 || at[axis]==f.n[axis]-1))return;
        double lap=f.clamped(i-1,j,k)+f.clamped(i+1,j,k)+f.clamped(i,j-1,k)+f.clamped(i,j+1,k)
                  +f.clamped(i,j,k-1)+f.clamped(i,j,k+1)-6*f.p[n];
        out.p[n]=f.p[n]+visc_dt_h2*lap+dt_rho*force.p[n];
    });}
}
// Right-hand side of the pressure equation. Nothing flows through the ground.
KERNEL mac_rhs(int nx,int ny,int nz,double factor,int ground,double *ux,double *uy,double *uz,double *rhs,int workers) {
    const Faces u(nx,ny,nz,ux,uy,uz);const Field out={rhs,{nx,ny,nz}};const int floor_face[3]={ground?nx:0,ny,1};
    each(floor_face,1,[=](int i,int j,int k) {u[2].at(i,j,k)=0;});
    each(out.n,workers,[=](int i,int j,int k) {
        double below=ground&&k==0?0:u[2].at(i,j,k);
        out.at(i,j,k)=factor*(u[0].at(i+1,j,k)-u[0].at(i,j,k)+u[1].at(i,j+1,k)-u[1].at(i,j,k)+u[2].at(i,j,k+1)-below);
    });
}
// Take the pressure gradient off the velocity.
KERNEL mac_project_apply(int nx,int ny,int nz,double factor,int ground,int neumann,double *p,
                         double *ux,double *uy,double *uz,int workers) {
    const Faces faces(nx,ny,nz,ux,uy,uz);const Field pressure={p,{nx,ny,nz}};
    for(int axis=0;axis<3;++axis) {const Field u=faces[axis];each(u.n,workers,[=](int i,int j,int k) {
        int at[3]={i,j,k};
        int a=at[axis];double gradient;
        if(a==0) gradient=(neumann || (ground && axis==2))?0:2*p[pressure.index(at[0],at[1],at[2])];
        else if(a==pressure.n[axis]) {at[axis]--;gradient=neumann?0:-2*p[pressure.index(at[0],at[1],at[2])];}
        else {double high=p[pressure.index(at[0],at[1],at[2])];at[axis]--;gradient=high-p[pressure.index(at[0],at[1],at[2])];}
        u.at(i,j,k)-=factor*gradient;
    });}
}
// out: the largest |u| on each axis, then the largest |s| on each axis.
KERNEL mac_peaks(int nx,int ny,int nz,double *ux,double *uy,double *uz,double *sx,double *sy,double *sz,double *out,int workers) {
    const Faces u(nx,ny,nz,ux,uy,uz),s(nx,ny,nz,sx,sy,sz);
    for(int n=0;n<6;++n) {const Field f=n<3?u[n]:s[n-3];largest(f.n,workers,out+n,[=](int i,int j,int k) {return fabs(f.at(i,j,k));});}
}
// out: the largest disturbance on the open faces of the grid, m/s, and the sum of the squared divergence, 1/s^2.
KERNEL mac_stats(int nx,int ny,int nz,double h,int ground,double wx,double wy,double wz,
                 double *ux,double *uy,double *uz,double *out,int workers) {
    const Faces u(nx,ny,nz,ux,uy,uz);
    for(int axis=0;axis<3;++axis) {const Field f=u[axis];const double wind=axis==0?wx:axis==1?wy:wz;largest(f.n,workers,out,[=](int i,int j,int k) {
        bool open=i==0||i==f.n[0]-1||j==0||j==f.n[1]-1||k==f.n[2]-1||(!ground&&k==0);
        return open?fabs(f.at(i,j,k)-wind):0.;
    });}
    const int cells[3]={nx,ny,nz};
    total(cells,workers,out+1,[=](int i,int j,int k) {double d=u.outflow(i,j,k)/h;return d*d;});
}
// Air velocity at points anywhere, m/s.
KERNEL mac_sample(int nx,int ny,int nz,double h,double ox,double oy,double oz,double wx,double wy,double wz,
                  double *ux,double *uy,double *uz,int count,const double *xyz,double *out) {
    const Faces u(nx,ny,nz,ux,uy,uz);const int n[3]={1,1,count};
    each(n,1,[=](int,int,int p) {
        double x=(xyz[3*p]-ox)/h,y=(xyz[3*p+1]-oy)/h,z=(xyz[3*p+2]-oz)/h;
        out[3*p]=u[0].interpolate(x,y-.5,z-.5,wx);
        out[3*p+1]=u[1].interpolate(x-.5,y,z-.5,wy);
        out[3*p+2]=u[2].interpolate(x-.5,y-.5,z,wz);
    });
}
KERNEL mac_clear(int nx,int ny,int nz,double *sx,double *sy,double *sz,int workers) {
    const Faces s(nx,ny,nz,sx,sy,sz);
    for(int axis=0;axis<3;++axis) {const Field f=s[axis];each(f.n,workers,[=](int i,int j,int k) {f.at(i,j,k)=0;});}
}
// Add every source's force to s, spread over a Gaussian that sums to it within its reach. A row of `sources`: point (3) m,
// force (3) N, inverse covariance (3, 3) 1/m^2, reach (3) in cells. room: `stride` doubles of scratch for each source and
// axis. *failed becomes 1 for a source outside the grid.
KERNEL mac_deposit(int nx,int ny,int nz,double h,double ox,double oy,double oz,int count,const double *sources,
                   double *sx,double *sy,double *sz,double *room,int stride,double *failed,int workers) {
    const Faces out(nx,ny,nz,sx,sy,sz);
    each_source(count,workers,[=](int axis,int source,int task) {
        const double *point=sources+18*source,*q=point+6,*reach=point+15,origin[3]={ox,oy,oz};
        const Field &f=out[axis];double force=point[3+axis];if(force==0) return;
        double x[3];int lo[3],count[3];
        for(int d=0;d<3;++d) {
            x[d]=(point[d]-origin[d])/h-(d==axis?0.:.5);
            int base=int(floor(x[d])),far=int(reach[d]);
            lo[d]=base-far>0?base-far:0;int hi=base+far<f.n[d]-1?base+far:f.n[d]-1;
            count[d]=hi-lo[d]+1>0?hi-lo[d]+1:0;
        }
        if(!count[0]||!count[1]||!count[2]) {*failed=1;return;}
        double *weights=room+size_t(task)*stride;
        // Diagonal Gaussians factor exactly: O(nx+ny+nz) exponentials
        // instead of O(nx*ny*nz), with the same finite support.
        if(fabs(q[1])<1e-10 && fabs(q[2])<1e-10 && fabs(q[5])<1e-10) {
            double *w[3]={weights,weights+count[0],weights+count[0]+count[1]},sums[3]={0,0,0};
            for(int d=0;d<3;++d) for(int a=0;a<count[d];++a) {
                double delta=(lo[d]+a-x[d])*h,value=exp(-.5*q[4*d]*delta*delta);
                w[d][a]=value;sums[d]+=value;
            }
            double norm=sums[0]*sums[1]*sums[2];if(!(norm>0)) {*failed=1;return;}
            double scale=force/(h*h*h*norm);
            for(int i=0;i<count[0];++i) for(int j=0;j<count[1];++j) {
                double a=scale*w[0][i]*w[1][j];double *at=&f.at(lo[0]+i,lo[1]+j,lo[2]);const double *wz=w[2];
                #pragma omp simd
                for(int k=0;k<count[2];++k) add(at[k],a*wz[k]);
            }
        } else {
            double norm=0;size_t n=0;
            for(int i=0;i<count[0];++i) for(int j=0;j<count[1];++j) for(int k=0;k<count[2];++k) {
                double a=(lo[0]+i-x[0])*h,b=(lo[1]+j-x[1])*h,c=(lo[2]+k-x[2])*h;
                double value=exp(-.5*(q[0]*a*a+q[4]*b*b+q[8]*c*c+2*q[1]*a*b+2*q[2]*a*c+2*q[5]*b*c));
                weights[n++]=value;norm+=value;
            }
            if(!(norm>0)) {*failed=1;return;}double scale=force/(h*h*h*norm);n=0;
            for(int i=0;i<count[0];++i) for(int j=0;j<count[1];++j) for(int k=0;k<count[2];++k)
                add(f.at(lo[0]+i,lo[1]+j,lo[2]+k),scale*weights[n++]);
        }
    });
}
// Sparse face interpolation and area-average restriction for nested grids.
// The maps are topology-only and are constructed once when a patch changes.
KERNEL mac_prolong(int count,int terms,const long long *where,const long long *indices,const double *weights,
                   const double *coarse,double *fine) {
    const int n[3]={1,1,count};
    each(n,1,[=](int,int,int p) {
        double value=0;
        for(int t=0;t<terms;++t)value+=weights[size_t(t)*count+p]*coarse[indices[size_t(t)*count+p]];
        fine[where[p]]=value;
    });
}
KERNEL mac_restrict(int nx,int ny,int nz,int fx,int fy,int fz,int axis,int ratio,int ox,int oy,int oz,double *fine,double *coarse) {
    const Field f={fine,{fx,fy,fz}},c={coarse,{nx,ny,nz}};
    int counts[3]={fx/ratio,fy/ratio,fz/ratio},factors[3]={ratio,ratio,ratio};
    counts[axis]=(f.n[axis]-1)/ratio+1;factors[axis]=1;
    const double inv=1./(ratio*ratio);
    each(counts,1,[=](int i,int j,int k) {
        double sum=0;
        for(int a=0;a<factors[0];++a)for(int b=0;b<factors[1];++b)for(int d=0;d<factors[2];++d)
            sum+=f.at(i*ratio+a,j*ratio+b,k*ratio+d);
        c.at(i+ox,j+oy,k+oz)=sum*inv;
    });
}
// Mark the rows of cells along x, y and z (nx + ny + nz marks) in which the air moves faster than the threshold.
KERNEL mac_active(int nx,int ny,int nz,double wx,double wy,double wz,double *ux,double *uy,double *uz,double threshold,
                  long long *marks,int workers) {
    const Faces u(nx,ny,nz,ux,uy,uz);const int cells[3]={nx,ny,nz};const double limit=threshold*threshold;
    each(cells,workers,[=](int i,int j,int k) {
        double x=.5*(u[0].at(i,j,k)+u[0].at(i+1,j,k))-wx;
        double y=.5*(u[1].at(i,j,k)+u[1].at(i,j+1,k))-wy;
        double z=.5*(u[2].at(i,j,k)+u[2].at(i,j,k+1))-wz;
        if(x*x+y*y+z*z>limit && !(marks[i]&marks[nx+j]&marks[nx+ny+k])) marks[i]=marks[nx+j]=marks[nx+ny+k]=1;
    });
}
