#ifndef MANIPULATION_TASKS_H
#define MANIPULATION_TASKS_H

#include <ros/ros.h>

#include <re_states/enum_aliases.h>

struct Table
{
  double height;
  double offset_x;
  double offset_y;
  double offset_z;
  double move_z;
  double object_detect_z;
};

enum TaskEnum
{
  // kArmLookTablefirst,
  kArmNav,
  kArmLookTable,
  kGetTableHeight,
  kFindObject,
  kBaseAlignObject,
  kBaseCheckState,
  kBaseMoveRight,
  kBaseMoveLeft,
  kBaseMoveLeftContainer,
  kStopBase,
  kStopBaseContainer,
  kStopBaseBeforeFinish,
  kFindObjectBeforeGrasp,
  kGripperReady,
  kArmPreGrasp,
  kArmGoDown,
  kGripperLoad,
  kArmWaypoint1,
  kArmWaypoint2,
  kArmLeftWaypointToTray,
  kArmGoTray,
  kGripperUnload,
  kArmAfterLoad1,
  kArmAfterLoad2,
  kArmAfterLoad3,
  kGripperOpenFully,
  kArmLookTableAgain,
  kUpdateItemListAndTray,
  kUpdateBestObjectList,
  kFinishTask,
  kFinishTask2,
  kAbortTask,
  kFindHole,
  kBaseAlignHole,
  kFindHoleBeforeUnload,
  kArmToUnload1,
  kArmToUnload2,
  kArmToUnload3,
  kArmPreUnload,
  kGripperSweep,
  kArmAfterUnload,
  kUpdateBestList,
  kUnloadShelf,
  kArmBeforeShelf,
  kArmToShelf,
  kArmAfterUnloadShelf,
  kCheckPlacement,
  kTriggerEmptySpace,
  kFindTable,
  kFindContainer,
  kBaseAlignContainer,
  kArmLookShelf,
  kBaseAlignToStation,
  kBaseMoveBackBeforeGrasp,
  kBaseMoveToObject,
  kBaseMoveBackAfterLoad,
  kBaseRecoverRight,
  kBaseRecoverLeft,
  kArmLookShelfAgain,
  kGetDepth,
  kWaitSignal,
  kGripperClap,
  kEmpty,
  kArmLiftOff,
  kBaseMoveBack,
  kBaseMoveBackAgain,
  kRemoveObject,
  kBaseRecoverCentre
};

class ManipulationTask
{
  public:
   TaskEnum now;
   TaskEnum last;
   std::vector<std::string> items;
   std::vector<std::pair<std::string, std::string>> place_items;

   ManipulationTask() : now(kArmLookTable), last(kEmpty) {}

   virtual ~ManipulationTask() {}

   std::string toString() const
   {
     switch (now)
     {
      //  case kArmLookTablefirst:        return "kArmLookTablefirst";
       case kArmNav:                   return "kArmNav";
       case kArmLookTable:             return "kArmLookTable";
       case kGetTableHeight:           return "kGetTableHeight";
       case kFindObject:               return "kFindObject";
       case kBaseAlignObject:          return "kBaseAlignObject";
       case kBaseCheckState:           return "kBaseCheckState";
       case kBaseMoveRight:            return "kBaseMoveRight";
       case kBaseMoveLeft:             return "kBaseMoveLeft";
       case kBaseMoveLeftContainer:    return "kBaseMoveLeftContainer";
       case kStopBase:                 return "kStopBase";
       case kStopBaseContainer:        return "kStopBaseContainer";
       case kStopBaseBeforeFinish:     return "kStopBaseBeforeFinish";
       case kFindObjectBeforeGrasp:    return "kFindObjectBeforeGrasp";
       case kGripperReady:             return "kGripperReady";
       case kArmPreGrasp:              return "kArmPreGrasp";
       case kArmGoDown:                return "kArmGoDown";
       case kGripperLoad:              return "kGripperLoad";
       case kArmWaypoint1:             return "kArmWaypoint1";
       case kArmWaypoint2:             return "kArmWaypoint2";
       case kArmLeftWaypointToTray:    return "kArmLeftWaypointToTray";
       case kArmGoTray:                return "kArmGoTray";
       case kGripperUnload:            return "kGripperUnload";
       case kArmAfterLoad1:            return "kArmAfterLoad1";
       case kArmAfterLoad2:            return "kArmAfterLoad2";
       case kArmAfterLoad3:            return "kArmAfterLoad3";
       case kGripperOpenFully:         return "kGripperOpenFully";
       case kArmLookTableAgain:        return "kArmLookTableAgain";
       case kUpdateItemListAndTray:    return "kUpdateItemListAndTray";
       case kUpdateBestObjectList:     return "kUpdateBestObjectList";
       case kFinishTask:               return "kFinishTask";
       case kFindHole:                 return "kFindHole";
       case kBaseAlignHole:            return "kBaseAlignHole";
       case kFindHoleBeforeUnload:     return "kFindHoleBeforeUnload";
       case kArmToUnload1:             return "kArmToUnload1";
       case kArmToUnload2:             return "kArmToUnload2";
       case kArmToUnload3:             return "kArmToUnload3";
       case kArmPreUnload:             return "kArmPreUnload";
       case kGripperSweep:             return "kGripperSweep";
       case kArmAfterUnload:           return "kArmAfterUnload";
       case kUpdateBestList:           return "kUpdateBestList";
       case kUnloadShelf:              return "kUnloadShelf";
       case kArmToShelf:               return "kArmToShelf";
       case kArmAfterUnloadShelf:      return "kArmAfterUnloadShelf";
       case kCheckPlacement:           return "kCheckPlacement";
       case kTriggerEmptySpace:        return "kTriggerEmptySpace";
       case kFindTable:                return "kFindTable";
       case kFindContainer:            return "kFindContainer";
       case kBaseAlignContainer:       return "kBaseAlignContainer";
       case kArmLookShelf:             return "kArmLookShelf";
       case kBaseAlignToStation:       return "kBaseAlignToStation";
       case kBaseMoveBackBeforeGrasp:  return "kBaseMoveBackBeforeGrasp";
       case kBaseMoveToObject:         return "kBaseMoveToObject";
       case kBaseMoveBackAfterLoad:    return "kBaseMoveBackAfterLoad";
       case kBaseRecoverRight:         return "kBaseRecoverRight";
       case kBaseRecoverLeft:          return "kBaseRecoverLeft";
       case kArmLookShelfAgain:        return "kArmLookShelfAgain";
       case kGetDepth:                 return "kGetDepth";
       case kWaitSignal:               return "kWaitSignal";
       case kGripperClap:              return "kGripperClap";
       case kArmLiftOff:               return "kArmLiftOff";
       case kFinishTask2:              return "kFinishTask2";
       case kAbortTask:              return "kAbortTask";
       case kArmBeforeShelf:           return "kArmBeforeShelf";
       case kBaseMoveBack:             return "kBaseMoveBack";
       case kBaseMoveBackAgain:             return "kBaseMoveBackAgain";
       case kRemoveObject:             return "kRemoveObject";
       case kBaseRecoverCentre:             return "kBaseRecoverCentre";

       default:
         ROS_ERROR("BUG: Unhandled State: %u", now);
         return "BUG UNKNOWN!";
     }
   }
};

#endif
