// MIT. OpenCL 1.2 runtime, using the system ICD; no Python GPU package required.
#define CL_TARGET_OPENCL_VERSION 120
#include <CL/cl.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

static thread_local std::string last_error;
static void check(cl_int code,const char *where){if(code!=CL_SUCCESS)throw std::runtime_error(std::string(where)+" failed, OpenCL status "+std::to_string(code));}
struct Context {
    cl_context context=nullptr;cl_device_id device=nullptr;cl_program program=nullptr;std::string name;
    Context(const char *source) {
        cl_uint count=0;check(clGetPlatformIDs(0,nullptr,&count),"platform count");std::vector<cl_platform_id> platforms(count);check(clGetPlatformIDs(count,platforms.data(),nullptr),"platforms");
        for(auto platform:platforms)if(clGetDeviceIDs(platform,CL_DEVICE_TYPE_GPU,1,&device,nullptr)==CL_SUCCESS)break;
        if(!device)throw std::runtime_error("No OpenCL GPU available to this process");
        char description[512]={};check(clGetDeviceInfo(device,CL_DEVICE_NAME,sizeof(description),description,nullptr),"device name");name=description;
        cl_int err;context=clCreateContext(nullptr,1,&device,nullptr,nullptr,&err);check(err,"create context");
        program=clCreateProgramWithSource(context,1,&source,nullptr,&err);check(err,"create program");
        err=clBuildProgram(program,1,&device,"-cl-std=CL1.2",nullptr,nullptr);
        if(err!=CL_SUCCESS){size_t size;clGetProgramBuildInfo(program,device,CL_PROGRAM_BUILD_LOG,0,nullptr,&size);std::string log(size,'\0');clGetProgramBuildInfo(program,device,CL_PROGRAM_BUILD_LOG,size,log.data(),nullptr);throw std::runtime_error("OpenCL build failed: "+log);}
    }
    ~Context(){if(program)clReleaseProgram(program);if(context)clReleaseContext(context);}
};
static Context &context(const char *source){static Context value(source);return value;}
struct Config {alignas(16) int size[4];alignas(16) float origin_h[4];alignas(16) float wind_rho[4];alignas(16) float params[4];};
// Page-aligned shared staging lets integrated GPUs use host memory directly.
// OpenCL read/write commands still provide the required coherency guarantees.
struct AlignedFloats {
    float *pointer=nullptr;size_t count=0;
    void resize(size_t n){std::free(pointer);count=n;
        if(posix_memalign(reinterpret_cast<void**>(&pointer),4096,((n*sizeof(float)+4095)/4096)*4096))throw std::bad_alloc();
        std::fill(pointer,pointer+n,0.f);}
    float *data(){return pointer;}size_t size()const{return count;}
    float &operator[](size_t at){return pointer[at];}
    ~AlignedFloats(){std::free(pointer);}
};
struct Grid {
    Context *ctx=nullptr;cl_command_queue queue=nullptr;int n[3],ground;double h,rho;size_t cells,faces;
    cl_mem u[3],a[3],source[3],p[2],basis[3],basis_transpose[3],eigen,cfg,peak_buffer;cl_uint peak_value=0;
    cl_kernel advect,diffuse,rhs,transform,apply;cl_kernel stages[6];bool blocked[6];
    std::vector<cl_mem> buffers;std::vector<cl_kernel> kernels;
    AlignedFloats host_u[3],host_s[3],host_p;
    bool profiling=false,initial=true;double profile[11]={};std::vector<cl_event> events;std::vector<int> event_kinds;
    template<class T>void arg(cl_kernel kernel,int index,T value){check(clSetKernelArg(kernel,index,sizeof(T),&value),"kernel argument");}
    cl_mem allocate(size_t count,const void *data=nullptr){cl_int err;cl_mem mem=clCreateBuffer(ctx->context,CL_MEM_READ_WRITE|(data?CL_MEM_COPY_HOST_PTR:0),count,const_cast<void*>(data),&err);check(err,"allocate buffer");buffers.push_back(mem);return mem;}
    cl_mem shared(AlignedFloats &host,size_t count){host.resize(count);cl_int err;
        cl_mem mem=clCreateBuffer(ctx->context,CL_MEM_READ_WRITE|CL_MEM_USE_HOST_PTR,count*sizeof(float),host.data(),&err);
        check(err,"allocate shared buffer");buffers.push_back(mem);return mem;}
    cl_kernel kernel(const char *name){cl_int err;cl_kernel value=clCreateKernel(ctx->program,name,&err);check(err,name);kernels.push_back(value);return value;}
    void launch(cl_kernel kernel,size_t count,size_t local=64){size_t global=((count+local-1)/local)*local;cl_event event;
        check(clEnqueueNDRangeKernel(queue,kernel,1,nullptr,&global,&local,0,nullptr,profiling?&event:nullptr),"enqueue kernel");
        if(profiling){events.push_back(event);event_kinds.push_back(kernel==advect?0:kernel==diffuse?1:kernel==rhs?2:kernel==apply?4:3);}}
    void initialise(int nx,int ny,int nz,int floor,int neumann,double spacing,double density,double nu,const double *origin,const double *wind,const double *inveigen,const char *text) {
        ctx=&context(text);n[0]=nx;n[1]=ny;n[2]=nz;ground=floor;h=spacing;rho=density;cells=size_t(nx)*ny*nz;faces=0;
        cl_int err;
        queue=clCreateCommandQueue(ctx->context,ctx->device,CL_QUEUE_PROFILING_ENABLE,&err);check(err,"create queue");
        Config config={{nx,ny,nz,ground},{float(origin[0]),float(origin[1]),float(origin[2]),float(h)},
                       {float(wind[0]),float(wind[1]),float(wind[2]),float(rho)},{float(nu),float(neumann),0,0}};
        cfg=allocate(sizeof(config),&config);peak_buffer=allocate(sizeof(cl_uint));
        std::vector<float> value(cells);for(size_t i=0;i<cells;++i)value[i]=inveigen[i];eigen=allocate(cells*sizeof(float),value.data());
        for(int axis=0;axis<3;++axis){size_t count=size_t(nx+(axis==0))*(ny+(axis==1))*(nz+(axis==2));faces+=count;
            u[axis]=shared(host_u[axis],count);a[axis]=allocate(count*sizeof(float));source[axis]=shared(host_s[axis],count);
            int size=n[axis];std::vector<float> matrix(size*size);double pi=std::acos(-1.);
            for(int k=0;k<size;++k)for(int j=0;j<size;++j){double v;
                if(neumann)v=std::sqrt(2./size)*std::cos(pi*k*(j+.5)/size)*(k==0?1/std::sqrt(2.):1);
                else if(axis==2&&ground)v=std::sqrt(2./size)*std::cos(pi*(k+.5)*(j+.5)/size);
                else v=std::sqrt(2./size)*std::sin(pi*(k+1)*(j+.5)/size)*(k==size-1?1/std::sqrt(2.):1);
                matrix[k*size+j]=v;}
            basis[axis]=allocate(matrix.size()*sizeof(float),matrix.data());
            std::vector<float> transposed(matrix.size());for(int i=0;i<size;++i)for(int j=0;j<size;++j)transposed[i*size+j]=matrix[j*size+i];
            basis_transpose[axis]=allocate(transposed.size()*sizeof(float),transposed.data());
        }
        p[0]=shared(host_p,cells);p[1]=allocate(cells*sizeof(float));
        advect=kernel("advect");diffuse=kernel("diffuse_force");rhs=kernel("pressure_rhs");transform=kernel("transform_tiled");apply=kernel("apply_projection");
        for(int i=0;i<3;++i){arg(advect,i,u[i]);arg(advect,i+3,a[i]);arg(diffuse,i,a[i]);arg(diffuse,i+3,source[i]);arg(diffuse,i+6,u[i]);arg(rhs,i,u[i]);arg(apply,i,u[i]);}
        for(int stage=0;stage<6;++stage){int axis=stage<3?stage:5-stage,inverse=int(stage>=3);
            size_t columns=axis==0?size_t(n[1])*n[2]:n[2],rows=axis==2?size_t(n[0])*n[1]:n[axis];
            blocked[stage]=std::min(rows,columns)>=24 && cells>=32768;
            stages[stage]=blocked[stage]?kernel("transform_blocked"):(stage==0?transform:kernel("transform_tiled"));
            arg(stages[stage],0,p[stage%2]);arg(stages[stage],1,p[1-stage%2]);
            arg(stages[stage],2,((axis==2)!=bool(inverse))?basis_transpose[axis]:basis[axis]);
            arg(stages[stage],3,eigen);arg(stages[stage],4,cfg);arg(stages[stage],5,axis);arg(stages[stage],6,inverse);arg(stages[stage],7,int(stage==2));}
        arg(advect,8,peak_buffer);arg(advect,6,cfg);arg(diffuse,9,cfg);arg(rhs,3,p[0]);arg(rhs,4,cfg);arg(apply,3,p[0]);arg(apply,4,cfg);
    }
    void advance(double dt,int steps,double *ux,double *uy,double *uz,const double *sx,const double *sy,const double *sz,double *pressure) {
        auto begin=std::chrono::steady_clock::now();
        for(auto event:events)clReleaseEvent(event);events.clear();event_kinds.clear();std::fill(profile,profile+11,0.);
        double *vel[3]={ux,uy,uz};const double *src[3]={sx,sy,sz};
        for(int axis=0;axis<3;++axis){auto &hu=host_u[axis];auto &hs=host_s[axis];bool dirty=initial;
            for(size_t i=0;i<hu.size();++i){float value=vel[axis][i];dirty|=value!=hu[i];hu[i]=value;hs[i]=src[axis][i];}
            if(dirty)check(clEnqueueWriteBuffer(queue,u[axis],CL_FALSE,0,hu.size()*sizeof(float),hu.data(),0,nullptr,nullptr),"upload velocity");
            check(clEnqueueWriteBuffer(queue,source[axis],CL_FALSE,0,hs.size()*sizeof(float),hs.data(),0,nullptr,nullptr),"upload forcing");}
        auto after_upload=std::chrono::steady_clock::now();
        cl_uint zero=0;check(clEnqueueFillBuffer(queue,peak_buffer,&zero,sizeof(zero),0,sizeof(zero),0,nullptr,nullptr),"clear CFL peak");
        float sub=dt/steps,dt_h=sub/h,rhs_factor=rho/(sub*h),apply_factor=sub/(rho*h);
        arg(advect,7,dt_h);arg(diffuse,10,sub);arg(rhs,5,rhs_factor);arg(apply,5,apply_factor);
        for(int step=0;step<steps;++step){launch(advect,faces);launch(diffuse,faces);
            launch(rhs,cells);
            for(int stage=0;stage<6;++stage){int axis=stage<3?stage:5-stage;
                size_t local[3]={8,8,1};
                size_t columns=axis==0?size_t(n[1])*n[2]:n[2],rows=axis==2?size_t(n[0])*n[1]:n[axis];
                size_t tile=blocked[stage]?32:8;
                size_t global[3]={((columns+tile-1)/tile)*8,((rows+tile-1)/tile)*8,size_t(axis==1?n[0]:1)};cl_event event;
                check(clEnqueueNDRangeKernel(queue,stages[stage],3,nullptr,global,local,0,nullptr,profiling?&event:nullptr),"enqueue tiled transform");
                if(profiling){events.push_back(event);event_kinds.push_back(3);}}
            launch(apply,faces);
        }
        auto after_launch=std::chrono::steady_clock::now();
        for(int axis=0;axis<3;++axis)check(clEnqueueReadBuffer(queue,u[axis],CL_FALSE,0,host_u[axis].size()*sizeof(float),host_u[axis].data(),0,nullptr,nullptr),"download velocity");
        check(clEnqueueReadBuffer(queue,p[0],CL_FALSE,0,cells*sizeof(float),host_p.data(),0,nullptr,nullptr),"download pressure");
        check(clEnqueueReadBuffer(queue,peak_buffer,CL_FALSE,0,sizeof(peak_value),&peak_value,0,nullptr,nullptr),"read CFL peak");
        check(clFinish(queue),"finish step");auto after_wait=std::chrono::steady_clock::now();
        for(int axis=0;axis<3;++axis)for(size_t i=0;i<host_u[axis].size();++i)vel[axis][i]=host_u[axis][i];
        for(size_t i=0;i<cells;++i)pressure[i]=host_p[i];
        initial=false;
        if(profiling){cl_ulong first=0,last=0;
            for(size_t i=0;i<events.size();++i){cl_ulong start,end;check(clGetEventProfilingInfo(events[i],CL_PROFILING_COMMAND_START,sizeof(start),&start,nullptr),"profile start");
                check(clGetEventProfilingInfo(events[i],CL_PROFILING_COMMAND_END,sizeof(end),&end,nullptr),"profile end");
                if(!i)first=start;last=end;profile[event_kinds[i]]+=(end-start)*1e-6;}
            profile[7]=std::chrono::duration<double,std::milli>(after_upload-begin).count();
            profile[8]=std::chrono::duration<double,std::milli>(after_launch-after_upload).count();
            profile[9]=std::chrono::duration<double,std::milli>(after_wait-after_launch).count();
            profile[10]=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-after_wait).count();
            profile[5]=(last-first)*1e-6;profile[6]=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();}
    }
    ~Grid(){if(queue)clFinish(queue);for(auto event:events)clReleaseEvent(event);for(auto k:kernels)clReleaseKernel(k);for(auto b:buffers)clReleaseMemObject(b);if(queue)clReleaseCommandQueue(queue);}
};
extern "C" {
const char *gpu_error(){return last_error.c_str();}
void *gpu_create(int nx,int ny,int nz,int ground,int neumann,double h,double rho,double nu,const double *origin,const double *wind,const double *inveigen,const char *text){
    try{auto grid=std::make_unique<Grid>();grid->initialise(nx,ny,nz,ground,neumann,h,rho,nu,origin,wind,inveigen,text);return grid.release();}catch(const std::exception &e){last_error=e.what();return nullptr;}}
int gpu_advance(void *handle,double dt,int steps,double *ux,double *uy,double *uz,const double *sx,const double *sy,const double *sz,double *pressure){
    try{static_cast<Grid*>(handle)->advance(dt,steps,ux,uy,uz,sx,sy,sz,pressure);return 0;}catch(const std::exception &e){last_error=e.what();return -1;}}
const char *gpu_device(void *handle){return static_cast<Grid*>(handle)->ctx->name.c_str();}
double gpu_peak(void *handle){auto grid=static_cast<Grid*>(handle);float value;std::memcpy(&value,&grid->peak_value,sizeof(value));return std::sqrt(value);}
void gpu_profile_set(void *handle,int enabled){static_cast<Grid*>(handle)->profiling=enabled;}
void gpu_profile_get(void *handle,double *out){auto grid=static_cast<Grid*>(handle);std::copy(grid->profile,grid->profile+11,out);}
void gpu_destroy(void *handle){delete static_cast<Grid*>(handle);}
}
