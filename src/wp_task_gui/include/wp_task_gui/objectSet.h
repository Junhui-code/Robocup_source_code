#pragma once

#include <QStringList>

namespace ObjectSets {

    // Basic Object Set
    const QStringList BasicObjectSet = {
        "F20_20_B", "F20_20_G", "S40_40_B", "S40_40_G", "M20", "M30", "M20_100"
        // Add more names if needed
    };

    // Advanced Object Set
    const QStringList AdvancedObjectSet = {
        "AllenKey", "Axis2", "Bearing2", "Drill", "Housing", "Motor2",
        "Spacer", "Screwdriver","Wrench"
        // Add more names if needed
    };

} // namespace ObjectSets