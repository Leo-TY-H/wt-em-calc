#include "../weapon_dispersion.h"
#include "../dispersion_table.h"
alignas(8) static unsigned char input[104],output[20];
static float table[512];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    unsigned kind,dispatch,seed;float value;
    __builtin_memcpy(&kind,input,4);__builtin_memcpy(&dispatch,input+4,4);__builtin_memcpy(&seed,input+8,4);__builtin_memcpy(&value,input+12,4);
    __builtin_memset(output,0xa5,20);float result[3];__builtin_memset(result,0xa5,12);unsigned ok;
    if(kind==0)ok=wt_sensor::release_sine(value,dispatch!=0,result[0]);
    else{
        static_assert(sizeof(wt_sensor::WeaponDispersion)==88,"Dispersion layout");
        wt_sensor::WeaponDispersion props;__builtin_memcpy(&props,input+16,88);
        __builtin_memcpy(table,wt_sensor::dispersion_table_bits,2048);
        ok=wt_sensor::weapon_dispersion(props,table,seed,dispatch!=0,result);
    }
    __builtin_memcpy(output,&ok,4);__builtin_memcpy(output+4,&seed,4);__builtin_memcpy(output+8,result,12);
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;auto f=std::fopen(argv[1],"rb"),e=std::fopen(argv[2],"rb");if(!f || !e)return 2;
    unsigned n=0,failed=0;unsigned char expected[20];size_t got;
    while((got=std::fread(input,1,104,f))!=0){
        if(got!=104 || std::fread(expected,1,20,e)!=20)return 3;
        test_evaluate();if(std::memcmp(expected,output,20)){if(failed<8)std::printf("mismatch %u\n",n);++failed;}++n;
    }
    if(std::ferror(f) || std::fgetc(e)!=EOF || std::ferror(e))return 3;
    std::fclose(f);std::fclose(e);std::printf("cases=%u failures=%u\n",n,failed);return failed?1:0;
}
#endif
