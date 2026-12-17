#include "Control/AsyncControlDesigner.h"

bool FAsyncControlDesigner::Initialize(EScenarioPreset ScenarioPreset)
{
    return ScenarioBuilder::InitializeScenario(
        DesignFullSys,
        DesignControlSys,
        ScenarioPreset
    );
}