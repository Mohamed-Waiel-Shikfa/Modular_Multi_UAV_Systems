// MIT. Same MAC operators as flow.py, with explicitly selected FP32 arithmetic.
typedef struct { int4 size; float4 origin_h; float4 wind_rho; float4 params; } Config;
inline int3 dims_for(int axis,int3 n) {return n+(int3)(axis==0,axis==1,axis==2);}
inline int index3(int3 q,int3 n) {return (q.x*n.y+q.y)*n.z+q.z;}
inline int3 coord3(int at,int3 n) {return (int3)(at/(n.y*n.z),(at/n.z)%n.y,at%n.z);}
inline float read_air(__global const float *u,int3 q,int3 n,float outside) {
    return any(q<0)||any(q>=n)?outside:u[index3(q,n)];
}
inline float read_clamp(__global const float *u,int3 q,int3 n) {return u[index3(clamp(q,(int3)(0),n-1),n)];}
inline float read_boundary(__global const float *u,int3 q,int3 n,float outside,int edge){return edge?read_clamp(u,q,n):read_air(u,q,n,outside);}
inline float interpolate(__global const float *u,float3 x,int3 n,float outside,int edge) {
    if(edge)x=clamp(x,(float3)(0),convert_float3(n-1));
    if(any(x<=-1.f)||any(x>=convert_float3(n))) return outside;
    int3 low=convert_int3(floor(x));float3 f=x-convert_float3(low);float sum=0;
    if(all(low>=0)&&all(low<n-1)) {
        int at=index3(low,n),sy=n.z,sx=n.y*n.z;
        return (1-f.x)*((1-f.y)*((1-f.z)*u[at]+f.z*u[at+1])+f.y*((1-f.z)*u[at+sy]+f.z*u[at+sy+1]))
              +f.x*((1-f.y)*((1-f.z)*u[at+sx]+f.z*u[at+sx+1])+f.y*((1-f.z)*u[at+sx+sy]+f.z*u[at+sx+sy+1]));
    }
    for(int a=0;a<2;++a) for(int b=0;b<2;++b) for(int c=0;c<2;++c)
        sum+=(a?f.x:1-f.x)*(b?f.y:1-f.y)*(c?f.z:1-f.z)*read_boundary(u,low+(int3)(a,b,c),n,outside,edge);
    return sum;
}
__kernel void advect(__global const float *u0,__global const float *u1,__global const float *u2,
    __global float *a0,__global float *a1,__global float *a2,__constant Config *cfg,float dt_h,volatile __global uint *peak) {
    int3 n=cfg->size.xyz;int count0=(n.x+1)*n.y*n.z,count1=n.x*(n.y+1)*n.z;
    int id=get_global_id(0),axis=0;
    if(id>=count0){id-=count0;axis=1;if(id>=count1){id-=count1;axis=2;}}
    int3 shape=dims_for(axis,n);float speed2=0;
    if(id<shape.x*shape.y*shape.z){
    int3 q=coord3(id,shape);float3 velocity;
    __global const float *input=axis==0?u0:axis==1?u1:u2;
    __global float *output=axis==0?a0:axis==1?a1:a2;
    for(int comp=0;comp<3;++comp) {
        if(comp==axis){velocity[comp]=input[id];continue;}
        __global const float *u=comp==0?u0:comp==1?u1:u2;
        int3 other=dims_for(comp,n);float sum=0;
        if(q[axis]>0 && q[axis]<other[axis] && q[comp]+1<other[comp]) {
            int3 stride=(int3)(other.y*other.z,other.z,1);int at=index3(q,other),a=stride[axis],b=stride[comp];
            sum=u[at-a]+u[at-a+b]+u[at]+u[at+b];
        }else for(int a=-1;a<=0;++a) for(int b=0;b<=1;++b) {int3 at=q;at[axis]+=a;at[comp]+=b;sum+=read_boundary(u,at,other,cfg->wind_rho[comp],(int)cfg->params.y);}
        velocity[comp]=.25f*sum;
    }
    output[id]=interpolate(input,convert_float3(q)-dt_h*velocity,shape,cfg->wind_rho[axis],(int)cfg->params.y);
    speed2=dot(velocity,velocity);
    }
    __local float peaks[64];int tid=get_local_id(0);peaks[tid]=speed2;
    barrier(CLK_LOCAL_MEM_FENCE);
    for(int stride=get_local_size(0)/2;stride;stride/=2){if(tid<stride)peaks[tid]=fmax(peaks[tid],peaks[tid+stride]);barrier(CLK_LOCAL_MEM_FENCE);}
    if(tid==0)atomic_max(peak,as_uint(peaks[0]));
}
__kernel void diffuse_force(__global const float *a0,__global const float *a1,__global const float *a2,
    __global const float *s0,__global const float *s1,__global const float *s2,
    __global float *u0,__global float *u1,__global float *u2,__constant Config *cfg,float dt) {
    int3 n=cfg->size.xyz;int c0=(n.x+1)*n.y*n.z,c1=n.x*(n.y+1)*n.z,id=get_global_id(0),axis=0;
    if(id>=c0){id-=c0;axis=1;if(id>=c1){id-=c1;axis=2;}}
    int3 shape=dims_for(axis,n);if(id>=shape.x*shape.y*shape.z)return;int3 q=coord3(id,shape);
    __global const float *a=axis==0?a0:axis==1?a1:a2;
    __global const float *s=axis==0?s0:axis==1?s1:s2;
    __global float *u=axis==0?u0:axis==1?u1:u2;
    if(cfg->params.y && (q[axis]==0 || q[axis]==shape[axis]-1))return;
    float lap=read_clamp(a,q+(int3)(1,0,0),shape)+read_clamp(a,q-(int3)(1,0,0),shape)
             +read_clamp(a,q+(int3)(0,1,0),shape)+read_clamp(a,q-(int3)(0,1,0),shape)
             +read_clamp(a,q+(int3)(0,0,1),shape)+read_clamp(a,q-(int3)(0,0,1),shape)-6*a[id];
    float h=cfg->origin_h.w;
    u[id]=cfg->size.w && axis==2 && q.z==0?0:a[id]+dt*(cfg->params.x/(h*h)*lap+s[id]/cfg->wind_rho.w);
}
__kernel void pressure_rhs(__global const float *u0,__global const float *u1,__global const float *u2,
    __global float *rhs,__constant Config *cfg,float factor) {
    int3 n=cfg->size.xyz;int id=get_global_id(0);if(id>=n.x*n.y*n.z)return;int3 q=coord3(id,n);
    int3 n0=dims_for(0,n),n1=dims_for(1,n),n2=dims_for(2,n);
    float div=u0[index3(q+(int3)(1,0,0),n0)]-u0[index3(q,n0)]
             +u1[index3(q+(int3)(0,1,0),n1)]-u1[index3(q,n1)]
             +u2[index3(q+(int3)(0,0,1),n2)]-(cfg->size.w && q.z==0?0:u2[index3(q,n2)]);
    rhs[id]=factor*div;
}
__kernel void apply_projection(__global float *u0,__global float *u1,__global float *u2,
    __global const float *pressure,__constant Config *cfg,float factor) {
    int3 n=cfg->size.xyz;int c0=(n.x+1)*n.y*n.z,c1=n.x*(n.y+1)*n.z,id=get_global_id(0),axis=0;
    if(id>=c0){id-=c0;axis=1;if(id>=c1){id-=c1;axis=2;}}
    int3 shape=dims_for(axis,n);if(id>=shape.x*shape.y*shape.z)return;int3 q=coord3(id,shape);
    __global float *u=axis==0?u0:axis==1?u1:u2;
    if(cfg->size.w && axis==2 && q.z==0){u[id]=0;return;}
    float gradient;
    if(cfg->params.y && (q[axis]==0 || q[axis]==n[axis]))return;
    if(q[axis]==0)gradient=2*pressure[index3(q,n)];
    else if(q[axis]==n[axis]){q[axis]--;gradient=-2*pressure[index3(q,n)];}
    else {float high=pressure[index3(q,n)];q[axis]--;gradient=high-pressure[index3(q,n)];}
    u[id]-=factor*gradient;
}

// Batched 8x8 GEMM tiles for the separable orthogonal pressure transforms.
// Every pressure equation and basis coefficient is unchanged; tiles reuse
// input values locally instead of issuing a strided global load per product.
__kernel void transform_tiled(__global const float *input,__global float *output,__global const float *basis,
    __global const float *inverse_eigen,__constant Config *cfg,int axis,int inverse,int divide) {
    int3 n=cfg->size.xyz;int col=get_global_id(0),row=get_global_id(1),batch=get_global_id(2);
    int lx=get_local_id(0),ly=get_local_id(1),count=n[axis];
    int columns=axis==0?n.y*n.z:n.z,rows=axis==2?n.x*n.y:count;
    __local float a[8][8],b[8][8];float sum=0;
    for(int block=0;block<count;block+=8){int ka=block+lx,kb=block+ly;
        if(axis==2){
            a[ly][lx]=(row<rows&&ka<count)?input[row*n.z+ka]:0;
            b[ly][lx]=(col<columns&&kb<count)?basis[kb*count+col]:0;
        }else{
            a[ly][lx]=(row<rows&&ka<count)?basis[row*count+ka]:0;
            int at=axis==0?kb*columns+col:(batch*n.y+kb)*n.z+col;
            b[ly][lx]=(col<columns&&kb<count)?input[at]:0;
        }
        barrier(CLK_LOCAL_MEM_FENCE);
        #pragma unroll
        for(int k=0;k<8;++k)sum+=a[ly][k]*b[k][lx];
        barrier(CLK_LOCAL_MEM_FENCE);
    }
    if(row<rows&&col<columns){int at=axis==1?(batch*n.y+row)*n.z+col:row*columns+col;
        output[at]=divide?sum*inverse_eigen[at]:sum;}
}

// Four-by-four register tiles per work-item increase reuse to eight FLOP/byte.
__kernel void transform_blocked(__global const float *input,__global float *output,__global const float *basis,
    __global const float *inverse_eigen,__constant Config *cfg,int axis,int inverse,int divide) {
    int3 n=cfg->size.xyz;int lx=get_local_id(0),ly=get_local_id(1),tid=ly*8+lx;
    int col0=get_group_id(0)*32,row0=get_group_id(1)*32,batch=get_global_id(2),count=n[axis];
    int columns=axis==0?n.y*n.z:n.z,rows=axis==2?n.x*n.y:count;
    __local float a[32][8],b[8][32];float sums[4][4];
    #pragma unroll
    for(int ry=0;ry<4;++ry)for(int cx=0;cx<4;++cx)sums[ry][cx]=0;
    for(int block=0;block<count;block+=8){
        for(int v=tid;v<256;v+=64){int ar=v/8,ak=v%8,bk=v/32,bc=v%32;
            int row=row0+ar,col=col0+bc,ka=block+ak,kb=block+bk;
            if(axis==2){a[ar][ak]=(row<rows&&ka<count)?input[row*n.z+ka]:0;b[bk][bc]=(col<columns&&kb<count)?basis[kb*count+col]:0;}
            else{a[ar][ak]=(row<rows&&ka<count)?basis[row*count+ka]:0;
                int at=axis==0?kb*columns+col:(batch*n.y+kb)*n.z+col;
                b[bk][bc]=(col<columns&&kb<count)?input[at]:0;}
        }
        barrier(CLK_LOCAL_MEM_FENCE);
        #pragma unroll
        for(int k=0;k<8;++k){
            #pragma unroll
            for(int ry=0;ry<4;++ry){float av=a[ly+8*ry][k];
                #pragma unroll
                for(int cx=0;cx<4;++cx)sums[ry][cx]+=av*b[k][lx+8*cx];}
        }
        barrier(CLK_LOCAL_MEM_FENCE);
    }
    for(int ry=0;ry<4;++ry)for(int cx=0;cx<4;++cx){int row=row0+ly+8*ry,col=col0+lx+8*cx;
        if(row<rows&&col<columns){int at=axis==1?(batch*n.y+row)*n.z+col:row*columns+col;
            output[at]=divide?sums[ry][cx]*inverse_eigen[at]:sums[ry][cx];}}
}
