"""Hydrogen power train with published parameters.

Fuel cell stack (PEM, air-breathing cathode)
  Open-circuit (Nernst):  E = 1.229 - 0.85e-3 (T - 298.15) + RT/(2F) ln(p_H2 * p_O2^0.5)
  Cell voltage (Larminie & Dicks, Fuel Cell Systems Explained, 2nd ed., eq. 3.20 form):
      V(i) = E - r (i + i_n) - A ln((i + i_n) / i_0) - m exp(n i)        i in mA/cm^2
  with the book's low-temperature PEM example values A = 0.06 V, i_0 = 0.067 mA/cm^2,
  i_n = 2 mA/cm^2 (fuel crossover), r = 30e-6 kOhm cm^2, m = 3e-5 V, n = 8e-3 cm^2/mA.
  Hydrogen use (Faraday):  mdot = N I M_H2 / (2 F) / U_f        (U_f = fuel utilisation, purge losses)
  System: net power = (gross - balance-of-plant) * DC-DC efficiency.
  Efficiency is reported against hydrogen's lower heating value, 119.96 MJ/kg.

Calibration target: Intelligent Energy IE-SOAR 800 W datasheet (800 W continuous, 24-48 V
regulated output, FCPM 1450 g, regulator 315 g, regulator output 0.9 barg, cylinders up to
350 bar). From its flight-time table (e.g. 9.0 L cylinder, 8.8 h at 400 W) the implied system
efficiency is about 50 % at 400 W net. The stack size below (cells x active area) is chosen to
hit that; the datasheet does not publish the cell count.

Tank: composite cylinder, real-gas density via the second virial coefficient
  rho = p M / (Z R T),  Z = 1 + B p / (R T),  B(H2, ~290 K) ~ 14 cm^3/mol
which gives about 24 kg/m^3 at 350 bar, 15 C (NIST: ~24.0 kg/m^3).
Below the regulator's minimum inlet pressure the remaining hydrogen is unusable.
"""
import math

R = 8.314462618
F = 96485.33212
M_H2 = 2.01588            # g/mol
LHV_J_PER_G = 119.96e3    # lower heating value of H2
LHV_CELL_V = LHV_J_PER_G * M_H2 / (2 * F)   # 1.253 V: cell voltage that would be 100 % LHV-efficient

# --- stack operating conditions ---
T_STACK = 333.15          # K (60 C)
P_ANODE = 1.9             # bar abs (regulator output 0.9 barg + ambient)
P_O2 = 0.21               # bar, air-breathing cathode at ambient pressure

# --- Larminie & Dicks PEM example parameters ---
LD_A = 0.06               # V, Tafel-type activation constant
LD_I0 = 0.067             # mA/cm^2 exchange current density
LD_IN = 2.0               # mA/cm^2 internal/crossover current
LD_R = 30e-6              # kOhm cm^2 area-specific resistance
LD_M = 3e-5               # V, concentration-loss constant
LD_N = 8e-3               # cm^2/mA

# --- stack size and system (calibrated to the IE-SOAR 800 datasheet) ---
N_CELLS = 48
AREA_CM2 = 60.0
U_FUEL = 0.97             # fuel utilisation (purge losses)
BOP_FIXED_W = 20.0        # blower, controller, valves
BOP_FRAC = 0.03           # blower load that scales with stack power
DCDC_EFF = 0.95
P_NET_MAX = 800.0         # datasheet maximum continuous power
RAMP_W_S = 150.0          # stack ramp limit (assumption: air supply / membrane hydration)

# --- tank ---
TANK_L = 0.5              # litres, small Type IV cylinder (assumption)
TANK_T = 288.15
B_VIRIAL = 14.0e-6        # m^3/mol
P_MIN_BAR = 5.0           # regulator minimum inlet: below this H2 is unusable


def nernst_voltage(T=T_STACK, p_h2=P_ANODE, p_o2=P_O2):
    return 1.229 - 0.85e-3 * (T - 298.15) + R * T / (2 * F) * math.log(p_h2 * math.sqrt(p_o2))


E_OC = nernst_voltage()


def cell_voltage_ma(i_ma):
    """Cell voltage at current density i (mA/cm^2)."""
    i = max(i_ma, 0.0)
    v = E_OC - LD_R * (i + LD_IN) - LD_A * math.log((i + LD_IN) / LD_I0) - LD_M * math.exp(LD_N * i)
    return max(v, 0.0)


def gross_power(i_ma):
    return N_CELLS * cell_voltage_ma(i_ma) * i_ma * AREA_CM2 / 1000.0


def _peak():
    best = (0.0, 0.0)
    for k in range(1, 2000):
        p = gross_power(k)
        if p > best[0]:
            best = (p, float(k))
    return best


P_GROSS_PEAK, I_PEAK_MA = _peak()


def net_from_gross(pg):
    return max(pg - BOP_FIXED_W - BOP_FRAC * pg, 0.0) * DCDC_EFF


def gross_for_net(p_net):
    """Invert net_from_gross (linear)."""
    if p_net <= 0:
        return 0.0
    return (p_net / DCDC_EFF + BOP_FIXED_W) / (1 - BOP_FRAC)


def current_for_gross(pg):
    """Current density (mA/cm^2) on the rising branch of the power curve."""
    lo, hi = 0.0, I_PEAK_MA
    for _ in range(50):
        mid = (lo + hi) / 2
        if gross_power(mid) < pg:
            lo = mid
        else:
            hi = mid
    return hi


def operating_point(p_net):
    """Everything about the stack when it delivers p_net watts to the bus."""
    pg = gross_for_net(p_net)
    i = current_for_gross(pg)
    v = cell_voltage_ma(i)
    amps = i * AREA_CM2 / 1000.0
    mdot = N_CELLS * amps * M_H2 / (2 * F) / U_FUEL          # g/s
    eff = p_net / (mdot * LHV_J_PER_G) if mdot > 0 else 0.0
    return {"p_net_w": p_net, "p_gross_w": pg, "i_ma_cm2": i, "v_cell": v, "v_stack": v * N_CELLS,
            "i_stack_a": amps, "h2_g_s": mdot, "eff_lhv": eff}


def h2_rate_g_s(p_net):
    return operating_point(p_net)["h2_g_s"] if p_net > 0 else 0.0


# ---------------- tank ----------------
def h2_density(p_bar, T=TANK_T):
    p = p_bar * 1e5
    z = 1 + B_VIRIAL * p / (R * T)
    return p * M_H2 * 1e-3 / (z * R * T)      # kg/m^3


def tank_mass_g(p_bar):
    return h2_density(p_bar) * TANK_L * 1e-3 * 1000


def tank_pressure_bar(mass_g, T=TANK_T):
    """Invert the virial equation: rho = pM/(ZRT), Z = 1 + Bp/(RT) => p = rho R T / (M - B rho)."""
    rho = mass_g / (TANK_L * 1e-3) / 1000.0    # kg/m^3
    return rho * R * T / (M_H2 * 1e-3 - B_VIRIAL * rho) / 1e5


UNUSABLE_G = tank_mass_g(P_MIN_BAR)
TANK_FULL_G = tank_mass_g(350.0)


if __name__ == "__main__":
    print(f"E_oc {E_OC:.3f} V, LHV cell voltage {LHV_CELL_V:.3f} V, gross peak {P_GROSS_PEAK:.0f} W at {I_PEAK_MA:.0f} mA/cm2")
    print(f"net at peak {net_from_gross(P_GROSS_PEAK):.0f} W")
    for p in (200, 400, 600, 800):
        o = operating_point(p)
        print({k: round(v, 4) for k, v in o.items()}, f"{o['h2_g_s']*3600:.1f} g/h")
    print(f"tank {TANK_L} L: full 350 bar {TANK_FULL_G:.1f} g, density {h2_density(350):.2f} kg/m3, unusable below {P_MIN_BAR} bar {UNUSABLE_G:.3f} g")
    print("3 g ->", round(tank_pressure_bar(3.0), 1), "bar")
    # datasheet check: 9 L cylinder at 350 bar, 400 W net
    m9 = h2_density(350) * 9.0
    print(f"9.0 L at 350 bar = {m9:.0f} g -> {m9/ (h2_rate_g_s(400)*3600):.1f} h at 400 W (datasheet 8.8 h)")
