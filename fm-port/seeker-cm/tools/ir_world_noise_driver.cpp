#include "../ir_world_inertial.h"
alignas(8) static unsigned char input[4],output[14392];
extern "C" unsigned char* test_input(){return input;}
extern "C" unsigned char* test_output(){return output;}
extern "C" void test_evaluate(){
    unsigned seed;__builtin_memcpy(&seed,input,4);wt_sensor::IrWorldNoiseTables table;wt_sensor::ir_initialize_noise(table,seed);
    static_assert(sizeof(table)==14392,"Four native arrays without their inter-array alignment gaps");__builtin_memcpy(output,&table,sizeof(table));
}
#if !defined(__wasm__)
#include <cstdio>
#include <cstring>
int main(int argc,char** argv){
    if(argc!=3)return 2;auto a=std::fopen(argv[1],"rb"),b=std::fopen(argv[2],"rb");if(!a||!b)return 2;
    unsigned n=0,failures=0;unsigned char expected[14392];size_t got;
    while((got=std::fread(input,1,4,a))!=0){if(got!=4||std::fread(expected,1,14392,b)!=14392)return 3;test_evaluate();if(std::memcmp(expected,output,14392)){if(failures<8){unsigned j=0;while(j<14392 && output[j]==expected[j])++j;std::printf("mismatch %u byte %u\n",n,j);}++failures;}++n;}
    if(std::ferror(a)||std::fgetc(b)!=EOF||std::ferror(b))return 3;std::fclose(a);std::fclose(b);std::printf("cases=%u failures=%u\n",n,failures);return failures?1:0;
}
#endif
