#pragma once
#include "cm_factory_image.h"
namespace wt_sensor {
struct CmFactoryOwnerGun {
 unsigned long long key,vtable;unsigned kind18,index10,field548;
};
struct CmFactoryOwnerLaunch {
 unsigned flags90;bool controller_present;
 const CmFactoryOwnerGun* const* guns308;unsigned count318;
};
//Current aircraft virtual+408=141000670. The actualCM record subtype is1,
//written by14143bec0. The low token word is gun+18; the high word is gun+10.
//Wrong subtype is an explicit different-class dependency, not a guessed reject.
template<class Services> inline bool cm_factory_owner408(const CmFactoryOwnerLaunch& p,
        unsigned char* wrapper,const unsigned char* record,unsigned char& result,Services& services){
 if(!wrapper||!record)return false;
 if(record[0x49]!=1)return false;
 const CmFactoryOwnerGun* selected=nullptr;
 if(!(p.flags90&0x10u)&&p.controller_present&&p.count318){
  if(!p.guns308)return false;
  unsigned token=cm_image_load<unsigned>(record,0x10);
  for(unsigned j=0;j<p.count318;++j){
   const auto* gun=p.guns308[j];if(!gun)return false;
   if(gun->kind18==(token&0xffffu)&&gun->index10==(token>>16)){selected=gun;break;}
  }
 }
 if(selected&&(selected->field548==2||selected->vtable==0x146da8458ull))
  return services.launcher_slot98(*selected,wrapper,record,result);
 if(!wrapper[0x10]){
  if(!services.wrapper_release_143386740(wrapper))return false;
  wrapper[0x10]=1;
 }
 result=1;return true;
}
enum class CmFactoryHandlerSource:unsigned {normal530,replacement538,special_static};
//RocketGun virtual+98=141448a10..141448b26. +30 calls the alreadyported
//141439a30 factory through14143bf00. A successful fresh wrapper then enters
//141437c10 (record/body setup, propulsion birth, catchup) exactly once.
template<class Services> inline bool cm_factory_gun98(bool normal_handler_present,
        unsigned char* wrapper,const unsigned char* record,unsigned char& result,Services& services){
 if(!wrapper||!record)return false;
 CmFactoryHandlerSource selected;
 if(record[0xe0]==1)selected=CmFactoryHandlerSource::special_static;
 else if(record[0xd8]==1)selected=CmFactoryHandlerSource::replacement538;
 else{
  if(!normal_handler_present){result=1;return true;}
  selected=CmFactoryHandlerSource::normal530;
 }
 float parameter5=0.f;unsigned char parameter6=0,code;
 if(!services.handler_slot30(selected,wrapper,record,parameter5,parameter6,code))return false;
 if(code==1){
  if(!wrapper[0x10]){
   if(!services.wrapper_release_143386740(wrapper))return false;
   wrapper[0x10]=1;
  }
 }else if(!wrapper[0x10]){
  if(!services.record_setup_141437c10(wrapper,record,parameter5,parameter6))return false;
 }
 result=code;return true;
}
} //namespace wt_sensor
