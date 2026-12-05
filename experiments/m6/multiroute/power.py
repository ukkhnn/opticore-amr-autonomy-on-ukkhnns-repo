"""Design sensitivity for the four unchanged family strata; no simulation data are generated."""
from functools import lru_cache
from math import comb, fsum


def pmf(n,p):
    return [comb(n,k)*p**k*(1-p)**(n-k) for k in range(n+1)]


@lru_cache(None)
def lower(n,k,tail):
    if k==0:
        return 0.
    coefficients = [comb(n,j) for j in range(k)]
    lo,hi = 0.,1.
    for _ in range(52):
        m=(lo+hi)/2
        probability=fsum(v*m**j*(1-m)**(n-j) for j,v in enumerate(coefficients))
        if probability>1-tail:
            lo=m
        else:
            hi=m
    return (lo+hi)/2


def power(ns,nd):
    upper0=lambda n,a:1-a**(1/n)
    tg,tc=.05/12,.05/16
    x,y,h=pmf(nd,10/48),pmf(nd,12/48),pmf(nd,23/48)
    gain_low=[lower(nd,i,tg) for i in range(nd+1)]
    pg=fsum(x[i]*y[j] for i in range(nd+1) for j in range(nd+1)
            if (gain_low[i]+gain_low[j])/3>upper0(nd,tg) and (i+j)/(3*nd)>=.05)
    pc=fsum(h[k] for k in range(nd+1) if upper0(ns,tc)+3*upper0(nd,tc)<=lower(nd,k,tc))
    kmin=next(i for i in range(1,ns+1) if upper0(ns,.05/4)<=lower(ns,i,.05/4))
    return {'static':ns,'per_dynamic_family':nd,'dynamic_completion':pg,'all_contacts':pc,
            'static_timeout':sum(pmf(ns,7/96)[kmin:]),'static_b1_only_min':kmin,
            'static_zero_discordance_upper':upper0(ns,.05/4)}


if __name__=='__main__':
    for ns,nd in [(224,88),(232,88),(232,96)]:
        print(power(ns,nd))
