// The physics steps of one control step, and a copy of what the reports need after each of them.
// The same as the loop in lean.py, without going back to Python between the steps.
#include <mujoco/mujoco.h>

// Returns the number of contacts if there is no room for them, otherwise 0.
int run(const mjModel* model, mjData* d, int steps, const double* ctrl,
        int springs, const int* spring_at, const double* spring,
        int room, float* force, float* velocity, float* angle, int* ncon, int* pairs, float* normal, float* slide) {
  mjModel* m = (mjModel*)model;
  const int nu = m->nu, nq = m->nq - 7;
  for (int k = 0; k < steps; k++) {
    for (int i = 0; i < nu; i++) d->ctrl[i] = ctrl[k * nu + i];
    for (int i = 0; i < springs; i++) m->qpos_spring[spring_at[i]] = spring[k * springs + i];
    mj_step(m, d);
    for (int i = 0; i < nu; i++) {
      force[k * nu + i] = (float)d->actuator_force[i];
      velocity[k * nu + i] = (float)d->actuator_velocity[i];
    }
    for (int i = 0; i < nq; i++) angle[k * nq + i] = (float)d->qpos[7 + i];
    const int n = d->ncon;
    if (n > room) return n;
    ncon[k] = n;
    int all = 1;
    for (int c = 0; c < n; c++) all &= d->contact[c].efc_address >= 0;
    for (int c = 0; c < n; c++) {
      const int row = d->contact[c].efc_address, at = k * room + c;
      pairs[2 * at] = d->contact[c].geom[0];
      pairs[2 * at + 1] = d->contact[c].geom[1];
      normal[at] = row >= 0 ? (float)d->efc_force[row] : 0;
      slide[2 * at] = all ? (float)d->efc_vel[row + 1] : 0;
      slide[2 * at + 1] = all ? (float)d->efc_vel[row + 2] : 0;
    }
  }
  return 0;
}
