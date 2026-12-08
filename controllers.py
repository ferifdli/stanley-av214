"""Hukum kendali. Konvensi: sudut setir delta positif = belok KIRI."""
import math


def stanley_steer(cte, he, v, k=1.0, k_soft=0.1, heading_gain=1.0):
    """Stanley (Hoffmann et al., 2007):
        delta = psi_e + atan( k * e / (k_soft + v) )
    psi_e = he (garis relatif mobil), e = cte (+ = garis di kiri)."""
    return heading_gain * he + math.atan2(k * cte, k_soft + abs(v))


def blf_steer(lat_at_rho, he, v, wheelbase, rho=0.4, alpha_bar_deg=33.0, kb=1.0, eps=1e-6):
    """Port BarrierLyapunovController dari kode Webots, diskalakan ke mobil kecil.
    alpha = sudut garis pada jarak rho (dibatasi oleh FOV alpha_bar).
    TANDA HARUS DIVERIFIKASI di lapangan sebelum dipakai."""
    alpha_bar = math.radians(alpha_bar_deg)
    alpha = math.asin(max(-0.9999, min(0.9999, lat_at_rho / rho)))
    if abs(alpha) >= alpha_bar:
        alpha = math.copysign(alpha_bar - 1e-4, alpha)
    v = max(abs(v), 1e-3)
    denom = math.sin(alpha_bar) ** 2 - math.sin(alpha) ** 2
    gamma = kb * math.sin(alpha) * math.cos(alpha) / (denom + eps)
    omega = (he + gamma) * v * (denom + eps) / (rho * kb * math.cos(alpha)) + gamma
    return math.atan2(wheelbase * omega, v)


def speed_profile(cte, he, c):
    v = c["v_max_mps"] / (1.0 + c["slow_cte_gain"] * abs(cte) + c["slow_he_gain"] * abs(he))
    return max(c["v_min_mps"], v)


class RateLimiter:
    def __init__(self, rate_per_s):
        self.rate = rate_per_s
        self.y = 0.0

    def __call__(self, x, dt):
        step = self.rate * max(dt, 1e-3)
        self.y += max(-step, min(step, x - self.y))
        return self.y

    def reset(self, y=0.0):
        self.y = y
