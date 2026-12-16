// Scripted flight through the whole core, for tools/cm_engine_check.py.
// cm_engine_test IMAGE KEYS GUNS OUT_DIR [PAGES]
//   KEYS  one character per tick: R flare, T chaff, B both, . none; "=N" at the end adds N idle ticks
//   GUNS  flat:first:second:chaff_first:chaff_second per dispenser, comma separated
// Writes poses.bin (one pose per tick), requests.txt, memory.bin (objects, then pages).
#include "cm_engine.h"
#include "gun_lowered.cpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>
static wt_cm_core::Engine engine;
namespace wt_sensor { namespace gun_lift { bool service(Machine&,U64 target,U64 site){return engine.serve(target,site);} } }
using namespace wt_cm_core;
int main(int argc,char** argv){
    if(argc<5)return 2;
    std::vector<U8> image;FILE* f=std::fopen(argv[1],"rb");if(!f)return 2;int ch;while((ch=std::fgetc(f))!=EOF)image.push_back(U8(ch));std::fclose(f);
    if(!engine.load(image.data(),unsigned(image.size())))return 3;
    unsigned n=0;for(char* s=std::strtok(argv[3],",");s;s=std::strtok(nullptr,",")){int a,b,c,d,e;if(std::sscanf(s,"%d:%d:%d:%d:%d",&a,&b,&c,&d,&e)!=5)return 2;engine.set_gun(n++,unsigned(a),b,c,U8(d),U8(e));}
    engine.start(1234567u,1,0.f);
    std::string keys=argv[2];unsigned idle=0;auto mark=keys.find('=');if(mark!=std::string::npos){idle=unsigned(std::atoi(keys.c_str()+mark+1));keys.resize(mark);}
    std::string dir=argv[4];FILE* poses=std::fopen((dir+"/poses.bin").c_str(),"wb");FILE* log=std::fopen((dir+"/requests.txt").c_str(),"w");
    unsigned total=unsigned(keys.size())+idle;const double step=0.02083333395421505;double worst=0,sum=0;unsigned most=0;
    static DecoyRow rows[layout::scene_capacity];
    for(unsigned k=1;k<=total;++k){
        char key=k<=keys.size()?keys[k-1]:'.';unsigned bits=key=='R'?1u:key=='T'?2u:key=='B'?3u:0u;
        double t=double(k)*step;EnginePose p{};   // a climbing, accelerating straight line with a slow roll
        p.velocity[0]=250.+2.*t;p.velocity[1]=12.;p.velocity[2]=-3.;
        p.position[0]=1000.+250.*t+t*t;p.position[1]=3000.+12.*t;p.position[2]=500.-3.*t;
        double a=.05+.01*t,b=.0875;p.attitude[0]=float(std::sin(a)*std::cos(b));p.attitude[1]=float(std::sin(a)*std::sin(b));p.attitude[2]=float(std::cos(a)*std::sin(b));p.attitude[3]=float(std::cos(a)*std::cos(b));
        p.rates[0]=.02;p.rates[1]=.001;p.rates[2]=.03;
        std::fwrite(&p,sizeof p,1,poses);
        std::clock_t c0=std::clock();int status=engine.step(bits,p,float(t),t);double ms=1000.*double(std::clock()-c0)/CLOCKS_PER_SEC;sum+=ms;if(ms>worst)worst=ms;
        for(unsigned j=0;j<engine.request_count;++j){auto& r=engine.requests[j];std::fprintf(log,"%u %u %u %u %u %d\n",k,r.gun,r.groups,r.index[0],r.index[1],r.requested);}
        unsigned live=engine.scene(rows,layout::scene_capacity);if(live>most)most=live;
        if(status){std::printf("tick %u: status %d at %llx, missing address %llx, unanswered call %llx, instructions %llu\n",k,status,engine.fault,engine.machine.missing,engine.unknown,engine.machine.instructions);std::fclose(log);std::fclose(poses);return 1;}
        if(k==keys.size() || k==total){
            std::printf("tick %u: live %u, digest %016llx, shared random %llx\n",k,live,engine.digest(),engine.rd(layout::shared_random,4));
            for(unsigned j=0;j<engine.gun_count;++j)std::printf("  gun %u: groups %d %d, synchronized %d, pending %u\n",j,engine.remaining(j,0),engine.remaining(j,1),int(short(engine.rd(layout::gun+0x1000*j+0x2c0,2))),unsigned(engine.rd(layout::gun+0x1000*j+0x528,1)));
            if(live && k==keys.size())for(unsigned j=0;j<live && j<6;++j)std::printf("  decoy %u type %u gun %u born %.4f life %.2f at %.2f %.2f %.2f velocity %.2f %.2f %.2f cloud %.3f\n",rows[j].id,rows[j].property,rows[j].gun,rows[j].birth,rows[j].lifetime,rows[j].position[0],rows[j].position[1],rows[j].position[2],rows[j].velocity[0],rows[j].velocity[1],rows[j].velocity[2],rows[j].cloud_radius);
        }
    }
    {U8 mass[36*16];float drag;unsigned n=engine.mass_rows(mass,drag);float total=0,m;for(unsigned j=0;j<n;++j){__builtin_memcpy(&m,mass+36*j,4);total+=m;}std::printf("dispensers add %.3f kg, drag %.6f, digest after %016llx\n",total,drag,engine.digest());}
    std::fclose(log);std::fclose(poses);
    std::printf("%u ticks, most live %u, mean %.3f ms, worst %.3f ms\n",total,most,sum/total,worst);
    f=std::fopen((dir+"/memory.bin").c_str(),"wb");std::fwrite(engine.block,1,layout::size,f);
    for(unsigned j=1;j<engine.page_end;++j){std::fwrite(&engine.regions[j].base,8,1,f);std::fwrite(engine.regions[j].data,1,0x1000,f);}
    std::fclose(f);return 0;
}
