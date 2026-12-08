// MIT. Double precision CPU kernels for the reference staggered-grid operators.
// No fast-math: retain IEEE finite checks and the reference boundary conditions.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>
#include <omp.h>

struct Field {
    double *p; int n[3];
    inline size_t index(int i,int j,int k) const { return (size_t(i)*n[1]+j)*n[2]+k; }
    inline double read(int i,int j,int k,double outside) const {
        if ((unsigned)i>=(unsigned)n[0] || (unsigned)j>=(unsigned)n[1] || (unsigned)k>=(unsigned)n[2]) return outside;
        return p[index(i,j,k)];
    }
    inline double clamped(int i,int j,int k) const {
        return p[index(std::clamp(i,0,n[0]-1),std::clamp(j,0,n[1]-1),std::clamp(k,0,n[2]-1))];
    }
    inline double interpolate(double x,double y,double z,double outside,bool edge=false) const {
        if(edge){x=std::clamp(x,0.,double(n[0]-1));y=std::clamp(y,0.,double(n[1]-1));z=std::clamp(z,0.,double(n[2]-1));}
        if (x<=-1 || y<=-1 || z<=-1 || x>=n[0] || y>=n[1] || z>=n[2]) return outside;
        int i=int(std::floor(x)),j=int(std::floor(y)),k=int(std::floor(z));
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
static void fields(int nx,int ny,int nz,double *x,double *y,double *z,Field f[3]) {
    f[0]={x,{nx+1,ny,nz}}; f[1]={y,{nx,ny+1,nz}}; f[2]={z,{nx,ny,nz+1}};
}
template<int Axis,int Component>
static inline double cross_velocity(const Field &f,int i,int j,int k,bool edge,double ambient) {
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
static double advect_component(const Field *f,const Field *out,double dt_h,const double *wind,bool edge,int workers) {
    const Field target=f[Axis];double peak2=0;
    #pragma omp parallel for num_threads(workers) collapse(2) reduction(max:peak2) schedule(static)
    for(int i=0;i<target.n[0];++i)for(int j=0;j<target.n[1];++j) {
        #pragma omp simd reduction(max:peak2)
        for(int k=0;k<target.n[2];++k) {
            size_t at=target.index(i,j,k);
            double x=Axis==0?target.p[at]:cross_velocity<Axis,0>(f[0],i,j,k,edge,wind[0]);
            double y=Axis==1?target.p[at]:cross_velocity<Axis,1>(f[1],i,j,k,edge,wind[1]);
            double z=Axis==2?target.p[at]:cross_velocity<Axis,2>(f[2],i,j,k,edge,wind[2]);
            peak2=std::max(peak2,x*x+y*y+z*z);
            out[Axis].p[at]=target.interpolate(i-x*dt_h,j-y*dt_h,k-z*dt_h,wind[Axis],edge);
        }
    }
    return peak2;
}
extern "C" {
void mac_sample(int nx,int ny,int nz,double h,const double *origin,const double *wind,
                double *ux,double *uy,double *uz,int count,const double *xyz,double *out) {
    Field f[3]; fields(nx,ny,nz,ux,uy,uz,f);
    for(int p=0;p<count;++p) {
        double x=(xyz[3*p]-origin[0])/h,y=(xyz[3*p+1]-origin[1])/h,z=(xyz[3*p+2]-origin[2])/h;
        out[3*p]=f[0].interpolate(x,y-.5,z-.5,wind[0]);
        out[3*p+1]=f[1].interpolate(x-.5,y,z-.5,wind[1]);
        out[3*p+2]=f[2].interpolate(x-.5,y-.5,z,wind[2]);
    }
}
void mac_advect(int nx,int ny,int nz,double dt_over_h,const double *wind,
                 double *ux,double *uy,double *uz,double *ax,double *ay,double *az,double *peak,int neumann,int workers) {
    Field f[3],out[3];fields(nx,ny,nz,ux,uy,uz,f);fields(nx,ny,nz,ax,ay,az,out);
    double p0=advect_component<0>(f,out,dt_over_h,wind,neumann,workers);
    double p1=advect_component<1>(f,out,dt_over_h,wind,neumann,workers);
    double p2=advect_component<2>(f,out,dt_over_h,wind,neumann,workers);
    *peak=std::sqrt(std::max({p0,p1,p2}));
}

void mac_diffuse_force(int nx,int ny,int nz,double visc_dt_h2,double dt_rho,
                      double *ax,double *ay,double *az,double *sx,double *sy,double *sz,
                      double *ux,double *uy,double *uz,int neumann,int workers) {
    Field a[3],s[3],out[3]; fields(nx,ny,nz,ax,ay,az,a);fields(nx,ny,nz,sx,sy,sz,s);fields(nx,ny,nz,ux,uy,uz,out);
    #pragma omp parallel num_threads(workers)
    {
        for(int axis=0;axis<3;++axis) {
            Field f=a[axis];size_t count=size_t(f.n[0])*f.n[1]*f.n[2];
            #pragma omp for collapse(2) schedule(static)
            for(int i=0;i<f.n[0];++i) for(int j=0;j<f.n[1];++j) {
              #pragma omp simd
              for(int k=0;k<f.n[2];++k) {
                size_t n=f.index(i,j,k);
                int at[3]={i,j,k};if(neumann && (at[axis]==0 || at[axis]==f.n[axis]-1))continue;
                double lap=f.clamped(i-1,j,k)+f.clamped(i+1,j,k)+f.clamped(i,j-1,k)+f.clamped(i,j+1,k)
                          +f.clamped(i,j,k-1)+f.clamped(i,j,k+1)-6*f.p[n];
                out[axis].p[n]=f.p[n]+visc_dt_h2*lap+dt_rho*s[axis].p[n];
              }
            }
        }
    }
}
void mac_rhs(int nx,int ny,int nz,double factor,int ground,double *ux,double *uy,double *uz,double *rhs,int workers) {
    Field f[3];fields(nx,ny,nz,ux,uy,uz,f);
    if(ground) for(int i=0;i<nx;++i) for(int j=0;j<ny;++j) f[2].p[f[2].index(i,j,0)]=0;
    const size_t count=size_t(nx)*ny*nz;
    #pragma omp parallel for num_threads(workers) collapse(2) schedule(static)
    for(int i=0;i<nx;++i) for(int j=0;j<ny;++j) {
      #pragma omp simd
      for(int k=0;k<nz;++k) {
        size_t n=(size_t(i)*ny+j)*nz+k;
        rhs[n]=factor*(f[0].p[f[0].index(i+1,j,k)]-f[0].p[f[0].index(i,j,k)]
                     +f[1].p[f[1].index(i,j+1,k)]-f[1].p[f[1].index(i,j,k)]
                     +f[2].p[f[2].index(i,j,k+1)]-f[2].p[f[2].index(i,j,k)]);
      }
    }
}
void mac_project_apply(int nx,int ny,int nz,double factor,int ground,int neumann,double *p,
                        double *ux,double *uy,double *uz,int workers) {
    Field f[3];fields(nx,ny,nz,ux,uy,uz,f); Field pressure={p,{nx,ny,nz}};
    #pragma omp parallel num_threads(workers)
    {
        for(int axis=0;axis<3;++axis) {
            Field u=f[axis];size_t count=size_t(u.n[0])*u.n[1]*u.n[2];
            #pragma omp for collapse(2) schedule(static)
            for(int i=0;i<u.n[0];++i) for(int j=0;j<u.n[1];++j) {
              #pragma omp simd
              for(int k=0;k<u.n[2];++k) {
                size_t n=u.index(i,j,k);int at[3]={i,j,k};
                int a=at[axis];double gradient;
                if(a==0) gradient=(neumann || (ground && axis==2))?0:2*p[pressure.index(at[0],at[1],at[2])];
                else if(a==pressure.n[axis]) {at[axis]--;gradient=neumann?0:-2*p[pressure.index(at[0],at[1],at[2])];}
                else {double high=p[pressure.index(at[0],at[1],at[2])];at[axis]--;gradient=high-p[pressure.index(at[0],at[1],at[2])];}
                u.p[n]-=factor*gradient;
              }
            }
        }
    }
}
// stats: maxima of |velocity|, |force/rho|, boundary disturbance; divergence RMS.
void mac_stats(int nx,int ny,int nz,double h,double rho,int ground,const double *wind,
                double *ux,double *uy,double *uz,double *sx,double *sy,double *sz,double *stats,int workers) {
    Field u[3],source[3];fields(nx,ny,nz,ux,uy,uz,u);fields(nx,ny,nz,sx,sy,sz,source);
    double maxima[3]={0,0,0},accel[3]={0,0,0},boundary=0;
    for(int axis=0;axis<3;++axis) {
        Field f=u[axis];size_t count=size_t(f.n[0])*f.n[1]*f.n[2];double umax=0,smax=0,bmax=0;
        #pragma omp parallel for num_threads(workers) collapse(2) reduction(max:umax,smax,bmax) schedule(static)
        for(int i=0;i<f.n[0];++i) for(int j=0;j<f.n[1];++j) {
          #pragma omp simd reduction(max:umax,smax,bmax)
          for(int k=0;k<f.n[2];++k) {
            size_t n=f.index(i,j,k);double value=f.p[n];umax=std::max(umax,std::abs(value));
            smax=std::max(smax,std::abs(source[axis].p[n])/rho);
            if(i==0||i==f.n[0]-1||j==0||j==f.n[1]-1||k==f.n[2]-1||(!ground&&k==0))
                bmax=std::max(bmax,std::abs(value-wind[axis]));
          }
        }
        maxima[axis]=umax;accel[axis]=smax;boundary=std::max(boundary,bmax);
    }
    double divergence=0;size_t count=size_t(nx)*ny*nz;
    #pragma omp parallel for num_threads(workers) collapse(2) reduction(+:divergence) schedule(static)
    for(int i=0;i<nx;++i) for(int j=0;j<ny;++j) {
      #pragma omp simd reduction(+:divergence)
      for(int k=0;k<nz;++k) {
        double d=(u[0].p[u[0].index(i+1,j,k)]-u[0].p[u[0].index(i,j,k)]
                 +u[1].p[u[1].index(i,j+1,k)]-u[1].p[u[1].index(i,j,k)]
                 +u[2].p[u[2].index(i,j,k+1)]-u[2].p[u[2].index(i,j,k)])/h;
        divergence+=d*d;
      }
    }
    stats[0]=std::sqrt(maxima[0]*maxima[0]+maxima[1]*maxima[1]+maxima[2]*maxima[2]);
    stats[1]=std::sqrt(accel[0]*accel[0]+accel[1]*accel[1]+accel[2]*accel[2]);
    stats[2]=boundary;stats[3]=std::sqrt(divergence/count);
}
}

extern "C" int mac_deposit(int nx,int ny,int nz,double h,const double *origin,int sources,
    const double *points,const double *forces,const double *precision,const double *sigma,
    double *sx,double *sy,double *sz,int workers) {
    Field out[3];fields(nx,ny,nz,sx,sy,sz,out);int error=0;
    #pragma omp parallel for num_threads(std::min(workers,3)) reduction(max:error) schedule(static)
    for(int axis=0;axis<3;++axis) {
        Field f=out[axis];std::fill(f.p,f.p+size_t(f.n[0])*f.n[1]*f.n[2],0.);
        std::vector<double> wx,wy,wz,weights;
        for(int first=0;first<sources;first+=64) {
            int last=std::min(first+64,sources),extent[3]={0,0,0};
            for(int p=first;p<last;++p) for(int d=0;d<3;++d)
                extent[d]=std::max(extent[d],int(std::ceil(3*sigma[3*p+d]/h))+1);
            for(int p=first;p<last;++p) {
                double force=forces[3*p+axis];if(force==0) continue;
                const double *q=precision+9*p;
                double x[3];int lo[3],hi[3],count[3];
                for(int d=0;d<3;++d) {
                    x[d]=(points[3*p+d]-origin[d])/h-(d==axis?0.:.5);
                    int base=int(std::floor(x[d]));lo[d]=std::max(0,base-extent[d]);hi[d]=std::min(f.n[d]-1,base+extent[d]);
                    count[d]=std::max(0,hi[d]-lo[d]+1);
                }
                if(!count[0]||!count[1]||!count[2]) {error=1;continue;}
                // Diagonal Gaussians factor exactly: O(nx+ny+nz) exponentials
                // instead of O(nx*ny*nz), with the same finite support.
                if(std::max({std::abs(q[1]),std::abs(q[2]),std::abs(q[5])})<1e-10) {
                    wx.resize(count[0]);wy.resize(count[1]);wz.resize(count[2]);
                    double sums[3]={0,0,0};std::vector<double>* w[3]={&wx,&wy,&wz};
                    for(int d=0;d<3;++d) for(int a=0;a<count[d];++a) {
                        double delta=(lo[d]+a-x[d])*h,value=std::exp(-.5*q[4*d]*delta*delta);
                        (*w[d])[a]=value;sums[d]+=value;
                    }
                    double norm=sums[0]*sums[1]*sums[2];if(!(norm>0)) {error=1;continue;}
                    double scale=force/(h*h*h*norm);
                    for(int i=0;i<count[0];++i) for(int j=0;j<count[1];++j) {
                        double a=scale*wx[i]*wy[j];double *at=f.p+f.index(lo[0]+i,lo[1]+j,lo[2]);
                        #pragma omp simd
                        for(int k=0;k<count[2];++k) at[k]+=a*wz[k];
                    }
                } else {
                    weights.resize(size_t(count[0])*count[1]*count[2]);double norm=0;size_t n=0;
                    for(int i=lo[0];i<=hi[0];++i) for(int j=lo[1];j<=hi[1];++j) for(int k=lo[2];k<=hi[2];++k) {
                        double a=(i-x[0])*h,b=(j-x[1])*h,c=(k-x[2])*h;
                        double value=std::exp(-.5*(q[0]*a*a+q[4]*b*b+q[8]*c*c+2*q[1]*a*b+2*q[2]*a*c+2*q[5]*b*c));
                        weights[n++]=value;norm+=value;
                    }
                    if(!(norm>0)) {error=1;continue;}double scale=force/(h*h*h*norm);n=0;
                    for(int i=lo[0];i<=hi[0];++i) for(int j=lo[1];j<=hi[1];++j) for(int k=lo[2];k<=hi[2];++k)
                        f.p[f.index(i,j,k)]+=scale*weights[n++];
                }
            }
        }
    }
    return error;
}

// Sparse face interpolation and area-average restriction for nested grids.
// The maps are topology-only and are constructed once when a patch changes.
extern "C" void mac_prolong(int count,int terms,const int64_t *where,const int64_t *indices,
                            const double *weights,const double *coarse,double *fine) {
    for(int n=0;n<count;++n) {
        double value=0;
        for(int t=0;t<terms;++t)value+=weights[size_t(t)*count+n]*coarse[indices[size_t(t)*count+n]];
        fine[where[n]]=value;
    }
}
extern "C" void mac_restrict(int nx,int ny,int nz,int fx,int fy,int fz,int axis,int ratio,
    int ox,int oy,int oz,const double *fine,double *coarse) {
    int shape[3]={nx,ny,nz},fs[3]={fx,fy,fz};
    int counts[3]={fx/ratio,fy/ratio,fz/ratio};
    counts[axis]=(fs[axis]-1)/ratio+1;
    int factors[3]={ratio,ratio,ratio};factors[axis]=1;
    const double inv=1./(ratio*ratio);
    for(int i=0;i<counts[0];++i)for(int j=0;j<counts[1];++j)for(int k=0;k<counts[2];++k) {
        double sum=0;int at[3]={i*ratio,j*ratio,k*ratio};
        for(int a=0;a<factors[0];++a)for(int b=0;b<factors[1];++b)for(int c=0;c<factors[2];++c)
            sum+=fine[(size_t(at[0]+a)*fy+at[1]+b)*fz+at[2]+c];
        coarse[(size_t(i+ox)*ny+j+oy)*nz+k+oz]=sum*inv;
    }
}

extern "C" void mac_bounds(int nx,int ny,int nz,const double *wind,double *ux,double *uy,double *uz,
                             double threshold,int64_t *bounds,int workers) {
    Field f[3];fields(nx,ny,nz,ux,uy,uz,f);
    int lx=nx,ly=ny,lz=nz,hx=-1,hy=-1,hz=-1;
    const double limit=threshold*threshold;
    #pragma omp parallel for num_threads(workers) collapse(2) reduction(min:lx,ly,lz) reduction(max:hx,hy,hz) schedule(static)
    for(int i=0;i<nx;++i)for(int j=0;j<ny;++j)for(int k=0;k<nz;++k) {
        double x=.5*(ux[f[0].index(i,j,k)]+ux[f[0].index(i+1,j,k)])-wind[0];
        double y=.5*(uy[f[1].index(i,j,k)]+uy[f[1].index(i,j+1,k)])-wind[1];
        double z=.5*(uz[f[2].index(i,j,k)]+uz[f[2].index(i,j,k+1)])-wind[2];
        if(x*x+y*y+z*z>limit){lx=std::min(lx,i);ly=std::min(ly,j);lz=std::min(lz,k);
            hx=std::max(hx,i);hy=std::max(hy,j);hz=std::max(hz,k);}
    }
    bounds[0]=hx<0?-1:lx;bounds[1]=ly;bounds[2]=lz;bounds[3]=hx;bounds[4]=hy;bounds[5]=hz;
}

extern "C" double mac_divergence_rms(int nx,int ny,int nz,double h,double *ux,double *uy,double *uz,int workers) {
    Field u[3];fields(nx,ny,nz,ux,uy,uz,u);double sum=0;
    #pragma omp parallel for num_threads(workers) collapse(2) reduction(+:sum) schedule(static)
    for(int i=0;i<nx;++i)for(int j=0;j<ny;++j) {
        #pragma omp simd reduction(+:sum)
        for(int k=0;k<nz;++k) {
            double d=(ux[u[0].index(i+1,j,k)]-ux[u[0].index(i,j,k)]+uy[u[1].index(i,j+1,k)]-uy[u[1].index(i,j,k)]
                     +uz[u[2].index(i,j,k+1)]-uz[u[2].index(i,j,k)])/h;
            sum+=d*d;
        }
    }
    return std::sqrt(sum/(size_t(nx)*ny*nz));
}
