#include <math.h>
#include <stddef.h>
/* Unloaded, zero-gain open-loop reduction of bench_rotor_m2.Plant._step.
   Final tracking scores always use the unmodified stock simulator. */
void closed_trace(const double *p, const double *commands, size_t n,
                 double dt, int substeps, const double *velocity, double kp, double kd, double cap, double *encoder) {
    double rotor = 0, output = 0, rotor_v = 0, output_v = 0;
    double damping = 0.6 * sqrt(p[6]*p[1]);
    for (size_t i=0; i<n; ++i) {
        encoder[i] = rotor;
        double measured_v=i ? (rotor-encoder[i-1])/(substeps*dt) : 0.;
        double effort=kp*(commands[i]-rotor)+kd*(velocity[i]-measured_v);
        effort = fmin(cap, fmax(-cap,effort));
        for (int k=0; k<substeps; ++k) {
            double delta = rotor-output, half_gap = p[5]*0.5;
            double twist = delta>half_gap ? delta-half_gap : (delta < -half_gap ? delta+half_gap : 0.);
            double gear = p[6]*twist + (twist ? damping*(rotor_v-output_v) : 0.);
            double friction = p[2]*tanh(rotor_v/0.01)+p[4]*rotor_v;
            rotor_v += dt*(effort-friction-gear)/p[0];
            output_v += dt*(gear-p[3]*tanh(output_v/0.01))/p[1];
            rotor += dt*rotor_v;
            output += dt*output_v;
        }
    }
}
