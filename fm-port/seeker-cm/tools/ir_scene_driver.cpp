#include "../ir_scene.h"
using namespace wt_sensor;
alignas(16) static unsigned char input[988],output[220];
static unsigned long long digest;static IrSceneSource sources[4];
static unsigned word(unsigned o){return image_word(input,o);}static float scalar(unsigned o){return image_float(input,o);}
static void trace(const void* p,unsigned n){auto bytes=static_cast<const unsigned char*>(p);for(unsigned i=0;i<n;++i)digest=(digest^bytes[i])*1099511628211ull;}
static void tag(unsigned kind,unsigned index){trace(&kind,4);trace(&index,4);}
static unsigned index(void* p){return unsigned(reinterpret_cast<unsigned long long>(p));}
static CandidatePose pose(void* p,float time){unsigned i=index(p);tag(2,i);trace(&time,4);CandidatePose out;__builtin_memcpy(&out,input+348+i*152,40);return out;}
static void bounds(void* p,int part,float* out){unsigned i=index(p);tag(3,i);trace(&part,4);__builtin_memcpy(out,input+388+i*152,24);}
static void extent(void* p,float* out){unsigned i=index(p);tag(4,i);__builtin_memcpy(out,input+412+i*152,24);}
static void signature(void* p,CandidateSignatureRequest& request,Record& out){unsigned i=index(p);tag(5,i);trace(&request,104);__builtin_memcpy(out.bytes,input+436+i*152,60);
    for(unsigned j=0;j<3;++j){float value=-request.incoming[j];__builtin_memcpy(out.bytes+4+j*4,&value,4);}}
static int parts(void* p){tag(6,index(p));return 0;}static PartDirection part(void*,const float*,int,float){return {};}
static int identity(void* p){unsigned i=index(p);tag(7,i);return int(word(496+i*152));}static unsigned status(void*){return 0;}
static unsigned enumerate(void*,const IrSceneQuery& q,IrSceneSpan& span){
    unsigned t=1;trace(&t,4);trace(q.origin,12);trace(q.axis,12);trace(&q.cosine,16);trace(&q.family,4);trace(&q.context_identity,4);
    unsigned char packet[16]{};image_word_set(packet,0,q.selection_flags);packet[4]=q.option4;packet[5]=q.option5;packet[6]=q.option6;image_float_set(packet,8,q.target_radius_min);packet[12]=q.option12;packet[13]=q.option13;trace(packet,16);
    span={sources,word(344),nullptr,true};return 0;}
static void release(void*,IrSceneSpan&){}
static bool ray(void*,const IrSceneRay& q,float& distance,unsigned&){
    unsigned i=q.source?index(q.source->candidate.context):0xffffffffu;tag(8,i);trace(q.origin,12);trace(q.direction,12);trace(&q.maximum,4);trace(&q.minimum,4);trace(&q.scale,4);trace(&distance,4);return word(956)!=0;}
static bool visible(void*,const float* origin,const float* direction,float distance,unsigned mask,bool a,bool b,bool c){
    unsigned t=9;trace(&t,4);trace(origin,12);trace(direction,12);trace(&distance,4);trace(&mask,4);unsigned char flags[3]={static_cast<unsigned char>(a),static_cast<unsigned char>(b),static_cast<unsigned char>(c)};trace(flags,3);return word(960)!=0;}
extern "C" unsigned char* test_input(){return input;}extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    digest=14695981039346656037ull;__builtin_memset(output,0,sizeof(output));if(word(344)>4){image_word_set(output,108,2);return;}
    for(unsigned i=0;i<4;++i)sources[i]={{reinterpret_cast<void*>(static_cast<unsigned long long>(i)),pose,bounds,extent,signature},parts,part,identity,status};
    unsigned char state[104];float body[11];__builtin_memcpy(state,input+184,104);__builtin_memcpy(body,input+288,44);signed char selected=static_cast<signed char>(word(340));ObservationOutput out{};
    IrSceneSettings settings{};settings.collector=1;settings.query_option4=input[972];settings.query_option6=input[973];settings.finite_sides=word(976)!=0;settings.aim_sources_mask=word(968);settings.context_identity=word(980);settings.candidate_threshold=scalar(964);settings.direction_threshold=scalar(984);
    IrSceneBindings world{nullptr,enumerate,release,ray,visible,status};
    unsigned result=ir_scene_observe(input,state,body,scalar(332),word(336)&1,word(336)&2,false,selected,out,settings,world);
    __builtin_memcpy(output,state,104);int chosen=selected;__builtin_memcpy(output+104,&chosen,4);image_word_set(output,108,result);__builtin_memcpy(output+112,&out,100);__builtin_memcpy(output+212,&digest,8);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;unsigned count=0,failures=0;unsigned char expected[220];size_t got;
    while((got=std::fread(input,1,sizeof(input),a))!=0){if(got!=sizeof(input)||std::fread(expected,1,sizeof(expected),b)!=sizeof(expected))return 3;test_evaluate();if(std::memcmp(output,expected,sizeof(output))){if(failures<8){std::printf("mismatch %u",count);for(unsigned j=0;j<220;++j)if(output[j]!=expected[j])std::printf(" %u:%02x/%02x",j,output[j],expected[j]);std::puts("");}++failures;}++count;}
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;std::printf("cases=%u failures=%u\n",count,failures);return failures?1:0;}
#endif
