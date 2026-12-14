#pragma once
// Shared pieces for the channel controller (channel_runtime.h): the verified plugin module, the controller base and the v2 plugin ABI.
// W16 (D28): the original four-channel controllers are gone from the control program; the old physics build keeps its own copy.
#include "shared/verified_module.h"
#include "shared/control_measurement.h"
#include "oceansim_kernel.h" // Plain legacy state/config ABI only; no kernel implementation link.
#include "control_plugin.h"
#include "control_plugin_v2.h"
#include <algorithm>
#include <chrono>
#include <iomanip>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <vector>

#include "shared/controller_contract.h"
