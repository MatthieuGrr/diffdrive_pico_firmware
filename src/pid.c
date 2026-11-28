#include "pid.h"

void pid_init(pid_t *p, float kp, float ki, float kd, float kff,
              float out_min, float out_max)
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->kff = kff;
    p->ff_offset = 0.0f;
    p->ref_alpha = 0.0f;
    p->out_min = out_min;
    p->out_max = out_max;
    pid_reset(p);
}

void pid_set_gains(pid_t *p, float kp, float ki, float kd)
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    /* L'integrale accumulee est conservee (la remettre a zero provoquerait
     * un a-coup en plein roulage) mais elle sera re-ecretee au prochain
     * cycle avec le nouveau ki. */
}

void pid_set_ff_offset(pid_t *p, float off)
{
    p->ff_offset = off;
}

void pid_set_ref_alpha(pid_t *p, float alpha)
{
    p->ref_alpha = alpha;
}

void pid_reset(pid_t *p)
{
    p->ref       = 0.0f;
    p->integ     = 0.0f;
    p->prev_meas = 0.0f;
    p->primed    = false;
    p->last_err  = 0.0f;
    p->last_out  = 0.0f;
    p->saturated = false;
}

float pid_update(pid_t *p, float setpoint, float measurement, float dt_s)
{
    return pid_update_clamped(p, setpoint, measurement, dt_s,
                              p->out_min, p->out_max);
}

float pid_update_clamped(pid_t *p, float setpoint, float measurement,
                         float dt_s, float lo, float hi)
{
    if (lo < p->out_min) lo = p->out_min;
    if (hi > p->out_max) hi = p->out_max;
    if (dt_s <= 0.0f) {
        return p->last_out;
    }

    /* Consigne vue par la boucle : la reponse attendue du moteur a la
     * consigne, pas la consigne elle-meme. Pendant un changement de consigne
     * c'est l'anticipation qui accelere ; le PI ne voit que l'ecart au
     * modele et n'accumule plus d'integrale pendant la montee (sinon elle
     * se paie en depassement). Initialisee sur la mesure au premier cycle. */
    float ref = setpoint;
    if (p->ref_alpha > 0.0f && p->ref_alpha < 1.0f) {
        if (!p->primed) p->ref = measurement;
        p->ref += p->ref_alpha * (setpoint - p->ref);
        ref = p->ref;
    }
    float err = ref - measurement;

    float p_term = p->kp * err;
    /* Anticipation : pente (kff) plus frottement sec. Le moteur au sol ne
     * part qu'au-dela d'une zone morte de rapport cyclique ; sans le terme
     * constant, c'est l'integrale qui doit la combler, lentement si ki est
     * bas, avec depassement s'il est haut. */
    float ff     = p->kff * setpoint;
    if (setpoint > 0.0f)      ff += p->ff_offset;
    else if (setpoint < 0.0f) ff -= p->ff_offset;

    /* Derive sur la mesure : d(err)/dt = -d(meas)/dt a consigne constante,
     * sans le pic parasite lors d'un echelon de consigne. */
    float d_term = 0.0f;
    if (p->primed && p->kd != 0.0f) {
        d_term = -p->kd * (measurement - p->prev_meas) / dt_s;
    }
    p->prev_meas = measurement;
    p->primed    = true;

    /* Integrale provisoire : on ne la valide qu'apres avoir constate si elle
     * pousse la sortie plus loin dans la saturation. */
    float integ_try = p->integ + err * dt_s;
    float out = ff + p_term + p->ki * integ_try + d_term;

    bool sat = false;
    if (out > hi) {
        out = hi;
        sat = true;
        if (err > 0.0f) integ_try = p->integ;    /* on gele l'integrale */
    } else if (out < lo) {
        out = lo;
        sat = true;
        if (err < 0.0f) integ_try = p->integ;
    }
    p->integ = integ_try;

    /* Second filet : la contribution integrale seule ne peut jamais depasser
     * la plage de sortie, meme apres un changement de gain a chaud. */
    if (p->ki > 0.0f) {
        float imax = p->out_max / p->ki;
        float imin = p->out_min / p->ki;
        if (p->integ > imax) p->integ = imax;
        if (p->integ < imin) p->integ = imin;
    } else {
        p->integ = 0.0f;
    }

    p->last_err  = err;
    p->last_out  = out;
    p->saturated = sat;
    return out;
}
