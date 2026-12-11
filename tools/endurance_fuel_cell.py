"""Use the judged PEM stack for private, offline endurance runs."""
from math import isfinite


def install(model):
    """Validate net bus power on this flight model's private fuel-flow hook."""
    stack = model.h2power

    def fuel_flow(net_w):
        if not isfinite(net_w) or not 0 <= net_w <= stack.P_NET_MAX:
            raise ValueError(f"Net stack request must be finite and between 0 and {stack.P_NET_MAX:g} W")
        return stack.h2_rate_g_s(net_w)

    model.h2_rate_g_s = fuel_flow
    return {"peak_gross_w": stack.P_GROSS_PEAK, "peak_current_density_ma_cm2": stack.I_PEAK_MA}
