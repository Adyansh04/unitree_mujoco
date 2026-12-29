#ifndef GROVE_G1_SCRIPTED_MOTION_H
#define GROVE_G1_SCRIPTED_MOTION_H

#include <mujoco/mujoco.h>

namespace grove_g1
{

/**
 * @brief Walks each mocap body that the scene gives a path on along it, to @p data's time.
 * @details
 * The path is a `<custom><numeric name="path_<body>">`: 1 to go round it for ever or 0 to stay at its
 * last point, then four numbers a point: x and y in the world, in metres, how long the body waits there,
 * in seconds, and how fast it goes on from there, in m/s. It walks the points in order and in straight
 * lines, facing the way it goes, and turns on the spot at each. It waits while a robot, whatever hangs
 * from a root body with actuators, stands right ahead of it: nothing in the scene could push it back.
 * Its height, and what it leans, stay as the scene has them.
 *
 * Called on the physics thread before each step. A reset starts a path again. A path the scene gives no
 * such body, or of too few numbers, is said once and left out.
 *
 * @param model The loaded model.
 * @param data Its data, whose `mocap_pos` and `mocap_quat` are written.
 */
void MoveScriptedBodies(const mjModel* model, mjData* data);

}  // namespace grove_g1

#endif  // GROVE_G1_SCRIPTED_MOTION_H
