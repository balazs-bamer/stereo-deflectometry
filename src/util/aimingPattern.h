#ifndef DEFLECTOMETRY_AIMING_PATTERN_H
#define DEFLECTOMETRY_AIMING_PATTERN_H

#include "Types.h"


namespace deflectometry {

class Display;

// The layout of the aiming pattern, in mm on the screen, see renderAimingPattern().
constexpr double gsAimingGridStep    = 50.;  // between the grid lines, which start at the screen centre
constexpr double gsAimingLineWidth   = 2.5;  // of the grid lines, the two axes are twice as wide
constexpr double gsAimingMarkerSize  = 28.;  // the side of an ArUco marker, its black border included
constexpr double gsAimingLabelHeight = 8.;   // of the digits of the cell labels and the ruler
constexpr double gsAimingRulerHeight = 40.;  // of the ruler band along the bottom edge
// Cells up to this many grid steps from the centre get a marker, so DICT_4X4_1000 has enough ids for them.
constexpr int    gsAimingCellRange   = 15;

// Renders the aiming pattern for the resolution and pixel size of aDisplay, black on white, shown in white, for
// Display::setContent(). It shows where a camera looks, in the mirror and directly. The sizes are the gsAiming*
// constants, in mm on the screen, so the pattern looks the same on any display. All lengths are measured from the
// screen centre, the world origin:
// - A grid of gsAimingGridStep, the two axes through the centre twice as wide.
// - In each whole cell above the ruler, an ArUco marker of DICT_4X4_1000, and under it the cell's top left corner
//   as "x,y" in cm. The cell from x = i·gsAimingGridStep and y = j·gsAimingGridStep has the marker id
//   (j + gsAimingCellRange)·(2·gsAimingCellRange + 1) + i + gsAimingCellRange, or none beyond gsAimingCellRange.
//   In the mirror they appear flipped, so a detector needs the flipped image.
// - In the cell right of the centre and above it, a large F instead: its mirror image can't pass for it.
// - Along the bottom edge, which the direct calibration view band sees, a ruler: ticks every 10 mm, longer every
//   50 and 100 mm, numbered with x in cm every 100 mm.
// Drawn on 8 bits, black on white, without antialiasing, so every pixel is 0 or 1.
DisplayContent renderAimingPattern(Display const& aDisplay);

}

#endif
