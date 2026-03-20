#pragma once
#include <re_states/navigation_states.h>
#include <re_states/manipulation_states.h>
#include <re_states/action_states.h>

#define ANSI_COLOR_GREEN "\x1b[32m"
#define ANSI_COLOR_RESET "\x1b[0m"

using navigation_states::MoveBase;
using navigation_states::MoveBaseLocal;

using manipulation_states::PerceiveDepth;

using action_states::ActionStates;

typedef std::shared_ptr<MoveBase> MoveBasePtr;
typedef std::shared_ptr<MoveBaseLocal> MoveBaseLocalPtr;

typedef std::shared_ptr<PerceiveDepth> PerceiveDepthPtr;

typedef std::shared_ptr<ActionStates> ActionStatesPtr;
