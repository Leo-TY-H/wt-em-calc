// Fleet check of the slider: reads "value maximum capacity" lines, prints "groups a b".
#include "cm_slider.h"
#include <cstdio>
int main(){int v,m,c;while(std::scanf("%d %d %d",&v,&m,&c)==3){wt_cm_core::SliderLoad s;if(!wt_cm_core::slider_load(v,m,c,s))return 1;std::printf("%d %d %d\n",s.groups,s.count[0],s.count[1]);}return 0;}
