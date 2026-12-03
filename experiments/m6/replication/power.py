"""Design-stage probability of passing the fixed static-timeout upper bound, without new data."""
from math import comb, fsum


def tail(n, p, k):
    return fsum(comb(n, i) * p**i * (1-p)**(n-i) for i in range(k,n+1))


def static_power(n, b1_only=7/48):
    # For zero candidate-only timeouts, its upper Clopper-Pearson limit is explicit.
    # The B1-only lower limit reaches it when the binomial upper tail falls below alpha.
    alpha = .05/4
    candidate_upper = 1-alpha**(1/n)
    threshold = next(i for i in range(1,n+1) if tail(n,candidate_upper,i) <= alpha)
    return threshold, tail(n,b1_only,threshold)


if __name__ == '__main__':
    for n in range(48,113,8):
        count, power = static_power(n)
        print(f'{n} static pairs: at least {count} B1-only timeouts, probability {power:.4%}')
