#pragma once
#include "rt.h"
#include "ir_fm_integration_resources.h"
struct IrFmGuestResourceBridge {
    wt_sensor::IrFmResourceBindings resources{};
    u64 controller=0,list=0;unsigned capacity=0;
};
//Root owns the bridge lifetime and replay restoration; reset it on fm_start.
void ir_fm_integration_bind_resources(IrFmGuestResourceBridge*);
bool ir_fm_integration_resource_dispatch(u64 owner,u64 slot,u64 argument,PyVal& result);
//Publishes the full supplied native order into the existing first-resource
//provider. This does not collect, aggregate, change counts or fire a launcher.
bool ir_fm_integration_publish_resources(IrFmGuestResourceBridge&,u64 fm,
        const unsigned long long* ordered,unsigned count);
void ir_fm_integration_reserve_rows(u64 descriptor,unsigned required);
