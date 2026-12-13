#pragma once
namespace wt_sensor {
struct CmWeaponMassInputs {
    unsigned char dropped2c2,external4c8,dynamic_count5b9;
    short synchronized2c0;int configured9c;
    bool first_ammunition_present,first_ammunition_resource_ready;
    float ammunition_mass4,launcher_mass4a8,drag_cx4b8;
    float cm_offset4ac[3],gun_frame98[12];
};
struct CmWeaponMassResult {float mass,position[3];};
//RocketGun virtual0, complete numeric1413ef750..1413ef8e2. It intentionally
//uses GROUP0/ENTRY0's resolved resource (overrideID then baseID), independent
//of current selected group, and resource registry147ba34f0/147ba3558 +4 mass.
//Do not replace this with a weighted real-world mass of flare/chaff contents.
inline bool cm_weapon_mass(const CmWeaponMassInputs& p,CmWeaponMassResult& output){
    CmWeaponMassResult result{};
    if(p.dropped2c2==1 || !p.first_ammunition_present){output=result;return true;}
    if(!p.first_ammunition_resource_ready)return false;
    const float* m=p.gun_frame98;const float* o=p.cm_offset4ac;
    result.position[0]=(m[6]*o[2]+(m[3]*o[1]+m[0]*o[0]))+m[9];
    result.position[1]=(m[7]*o[2]+(m[4]*o[1]+m[1]*o[0]))+m[10];
    result.position[2]=(o[2]*m[8]+(o[1]*m[5]+o[0]*m[2]))+m[11];
    float amount=p.dynamic_count5b9==1?float(p.synchronized2c0):float(p.configured9c);
    float ammunition=amount*p.ammunition_mass4;
    result.mass=(p.external4c8==1?p.launcher_mass4a8:0.f)+ammunition;
    output=result;return true;
}
//RocketGun virtual+8,1413ef900..1413ef925. Unlike the mass getter, any nonzero
//dropped byte suppresses drag. Ammo count is not part of this function.
inline float cm_weapon_external_drag(const CmWeaponMassInputs& p){
    return !p.dropped2c2 && p.external4c8==1?p.drag_cx4b8:0.f;
}
}
