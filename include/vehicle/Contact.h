#pragma once
// Car-to-car contact (G11: solid contact with the cars' real masses; each
// closing touch is a blow to both, Damage.h). Each body is a rectangle in plan (outlineOf: its nose, tail and
// sides, as measured on its model; mirrors stand out of it); where a point of one's outline (twelve round
// it) lies inside the other, a stiff spring with damping pushes them apart along the face it is
// nearest, with sliding friction along that face, equal and opposite on the
// two cars and applied at the corner (so a touch at the rear quarter turns
// the car hit, as it does). Per point, half the barriers' law (RaceCar: 2e5 N/m,
// damped), as a side in contact has several points pushing, with friction 0.3 of the normal force (painted steel on steel,
// a prior).
#include "vehicle/RaceCar.h"

namespace race {

// apply the contact forces for this step to both cars; returns the deepest
// overlap (m), 0 when apart
float carContact(RaceCar& a, RaceCar& b);

}  // namespace race
