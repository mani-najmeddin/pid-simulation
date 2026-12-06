def ziegler_nichols_reaction_curve(gain, delay, time_constant):
    kp = 1.2 * time_constant / (gain * delay)
    ti = 2.0 * delay
    td = 0.5 * delay
    return kp, kp / ti, kp * td


def simc_pi(gain, delay, time_constant, closed_loop_time=None):
    tc = delay if closed_loop_time is None else closed_loop_time
    kp = time_constant / (gain * (tc + delay))
    ti = min(time_constant, 4.0 * (tc + delay))
    return kp, kp / ti, 0.0


def pattern_search(cost, start, lower, upper, step=0.5, min_step=1e-3, max_iterations=200):
    best = list(start)
    best_cost = cost(best)
    iterations = 0
    while step > min_step and iterations < max_iterations:
        improved = False
        for i in range(len(best)):
            for factor in (1.0 + step, 1.0 / (1.0 + step)):
                trial = list(best)
                trial[i] = min(max(trial[i] * factor, lower[i]), upper[i])
                trial_cost = cost(trial)
                if trial_cost < best_cost:
                    best, best_cost = trial, trial_cost
                    improved = True
        if not improved:
            step *= 0.5
        iterations += 1
    return best, best_cost
