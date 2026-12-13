#pragma once
#include "radar_world_search.h"
/* Altered C++ translation for the game's 12-byte radar trial records.
 * The current14415bd80..14415cd70 has exactly the same990 instructions as the
 * retained143ff0d30 research function after relocating direct code addresses.
 * The translation below follows that researched nonbranchless pdqsort and its
 * native inlined heap movement; it is not the original library source.
 *
 * Copyright (c) 2015 Orson Peters
 * This software is provided 'as-is', without any express or implied warranty.
 * In no event will the authors be held liable for any damages arising from
 * the use of this software.
 * Permission is granted to anyone to use this software for any purpose,
 * including commercial applications, and to alter it and redistribute it
 * freely, subject to the following restrictions:
 * 1. The origin of this software must not be misrepresented; you must not
 * claim that you wrote the original software. If you use this software in a
 * product, an acknowledgment in the product documentation would be appreciated
 * but is not required.
 * 2. Altered source versions must be plainly marked as such, and must not be
 * misrepresented as being the original software.
 * 3. This notice may not be removed or altered from any source distribution.
 */
namespace wt_sensor {
struct RadarTrialSort {
    RadarSearchTrial* a;
    void swap(unsigned i,unsigned j){auto v=a[i];a[i]=a[j];a[j]=v;}
    bool less(unsigned i,unsigned j)const{return a[i].score<a[j].score;}
    void sort3(unsigned i,unsigned j,unsigned k){if(less(j,i))swap(i,j);if(less(k,j))swap(j,k);if(less(j,i))swap(i,j);}
    bool insertion(unsigned begin,unsigned end,bool partial=false){
        unsigned moves=0;for(unsigned cur=begin+1;cur<end;++cur){if(partial && moves>8)return false;
            if(less(cur,cur-1)){auto value=a[cur];unsigned hole=cur;while(hole>begin && value.score<a[hole-1].score){a[hole]=a[hole-1];--hole;}a[hole]=value;moves+=cur-hole;}}
        return true;
    }
    void adjust_heap(unsigned begin,unsigned hole,unsigned length,RadarSearchTrial value){
        unsigned top=hole,right=2*hole+2;while(right<length){unsigned child=a[begin+right].score<a[begin+right-1].score?right-1:right;a[begin+hole]=a[begin+child];hole=child;right=2*hole+2;}
        if(right==length){a[begin+hole]=a[begin+right-1];hole=right-1;}
        while(hole>top){unsigned parent=(hole-1)/2;if(value.score<=a[begin+parent].score)break;a[begin+hole]=a[begin+parent];hole=parent;}a[begin+hole]=value;
    }
    void heap(unsigned begin,unsigned end){unsigned length=end-begin;if(length<2)return;for(int hole=int((length-2)/2);hole>=0;--hole)adjust_heap(begin,unsigned(hole),length,a[begin+unsigned(hole)]);
        while(length>1){auto value=a[begin+length-1];a[begin+length-1]=a[begin];--length;adjust_heap(begin,0,length,value);}}
    unsigned partition_right(unsigned begin,unsigned end,bool& already){
        auto pivot=a[begin];unsigned first=begin+1,last=end;while(a[first].score<pivot.score)++first;
        if(first-1==begin){while(first<last){--last;if(a[last].score<pivot.score)break;}}
        else{--last;while(!(a[last].score<pivot.score))--last;}
        already=first>=last;while(first<last){swap(first,last);++first;--last;while(a[first].score<pivot.score)++first;while(!(a[last].score<pivot.score))--last;}
        unsigned pos=first-1;a[begin]=a[pos];a[pos]=pivot;return pos;
    }
    unsigned partition_left(unsigned begin,unsigned end){
        auto pivot=a[begin];unsigned first=begin,last=end-1;while(pivot.score<a[last].score)--last;
        if(last+1==end){while(first<last){++first;if(pivot.score<a[first].score)break;}}
        else{++first;while(!(pivot.score<a[first].score))++first;}
        while(first<last){swap(first,last);--last;++first;while(pivot.score<a[last].score)--last;while(!(pivot.score<a[first].score))++first;}
        a[begin]=a[last];a[last]=pivot;return last;
    }
    void loop(unsigned begin,unsigned end,unsigned budget,bool leftmost=true){
        for(;;){unsigned size=end-begin;if(size<24){insertion(begin,end);return;}unsigned mid=begin+size/2;
            if(size>128){sort3(begin,mid,end-1);sort3(begin+1,mid-1,end-2);sort3(begin+2,mid+1,end-3);sort3(mid-1,mid,mid+1);swap(begin,mid);}else sort3(mid,begin,end-1);
            if(!leftmost && !less(begin-1,begin)){begin=partition_left(begin,end)+1;continue;}
            bool already;unsigned pivot=partition_right(begin,end,already),left=pivot-begin,right=end-pivot-1;
            if(left<size/8 || right<size/8){if(--budget==0){heap(begin,end);return;}
                if(left>=24){swap(begin,begin+left/4);swap(pivot-1,pivot-left/4);if(left>128){swap(begin+1,begin+left/4+1);swap(begin+2,begin+left/4+2);swap(pivot-2,pivot-left/4-1);swap(pivot-3,pivot-left/4-2);}}
                if(right>=24){swap(pivot+1,pivot+1+right/4);swap(end-1,end-right/4);if(right>128){swap(pivot+2,pivot+2+right/4);swap(pivot+3,pivot+3+right/4);swap(end-2,end-1-right/4);swap(end-3,end-2-right/4);}}
            }else if(already && insertion(begin,pivot,true) && insertion(pivot+1,end,true))return;
            loop(begin,pivot,budget,leftmost);begin=pivot+1;leftmost=false;
        }
    }
};
inline void radar_search_sort(RadarSearchTrial* rows,unsigned count){if(count<2)return;unsigned budget=0;for(unsigned n=count;n>1;n>>=1)++budget;RadarTrialSort{rows}.loop(0,count,budget);}
}
