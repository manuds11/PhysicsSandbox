#pragma once

#include "Control/ControlSys.h"
#include "Scenarios/ScenarioBuilder.h"

class FAsyncControlDesigner
{
public:

    bool Initialize(EScenarioPreset ScenarioPreset);

private:

    FFullSys DesignFullSys;
    FControlSys DesignControlSys;
};