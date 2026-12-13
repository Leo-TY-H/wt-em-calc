// Portable native comparison driver. Exact same wire fixture as the WASM check.
#include "../signature.h"
#include <cstdio>
#include <cstring>
int main(int argc,char** argv) {
    if(argc!=3) return 2;
    FILE* input=std::fopen(argv[1],"rb"); FILE* expected=std::fopen(argv[2],"rb");
    if(!input||!expected) return 2;
    unsigned char p[0x348],e[64]; wt_sensor::Query q; wt_sensor::Record r;
    unsigned count=0,mismatches=0;
    while(std::fread(p,1,sizeof(p),input)==sizeof(p)) {
        if(std::fread(&q,1,sizeof(q),input)!=sizeof(q)||std::fread(e,1,sizeof(e),expected)!=sizeof(e))return 2;
        std::memset(&r,0xa5,sizeof(r));
        auto result=wt_sensor::signature(p,q,r); unsigned wanted;std::memcpy(&wanted,e,4);
        if(result!=wanted||std::memcmp(&r,e+4,60)) {
            if(mismatches<8) std::fprintf(stderr,"case %u status %u expected %u\n",count,result,wanted);
            ++mismatches;
        }
        ++count;
    }
    if(!std::feof(input)||std::fgetc(expected)!=EOF) return 2;
    std::fclose(input);std::fclose(expected);
    std::printf("{\"comparisons\":%u,\"mismatches\":%u}\n",count,mismatches);
    return mismatches?1:0;
}
