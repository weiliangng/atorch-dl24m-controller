import ast

src = open('dl24m_fuzz.py', encoding='utf-8').read()

old = '''    w = WEIGHTS[cursor_pos]
    if w != 10:
        raise ValueError("robust_place requires the ones cursor (pos 3)")
    # 1. floor: enough presses to clamp from any value <= 999.9W
    sim.press_burst("-", 1200, reliable=False)  # idempotent clamp
    sim.val = 1                                  # post-clamp ground truth
    # 2. climb with measure-and-top-up
    shortfalls = []
    for burst in range(max_bursts):
        meas = round(sim.power_w() * 10)
        shortfall = goal - meas                  # tenths
        if abs(shortfall) <= 1:                  # within 0.1W: done
            return sim.power_w(), burst, shortfalls
        shortfalls.append(shortfall / 10.0)
        if shortfall > 0:
            n = min(200, max(1, round(shortfall)))
            sim.press_burst("+", n, reliable=False)
        else:
            # measured above goal (metering offset region): correct down -
            # monotone descent, just as safe as the floor burst
            n = min(200, max(1, round(-shortfall)))
            sim.press_burst("-", n, reliable=False)
    return sim.power_w(), max_bursts, shortfalls'''

new = '''    w = WEIGHTS[cursor_pos]
    if w != 10:
        raise ValueError("robust_place requires the ones cursor (pos 3)")
    # 1. floor: enough 1W presses to clamp from any plausible value
    #    (sessions are trip-limited well below 1500W)
    sim.press_burst("-", 1500, reliable=False)  # idempotent clamp
    sim.val = 1                                  # post-clamp ground truth
    # 2. climb with measure-and-top-up; click count is scaled by the digit
    #    weight (10 tenths per click at the ones digit)
    shortfalls = []
    for burst in range(max_bursts):
        meas = round(sim.power_w() * 10)
        shortfall = goal - meas                  # tenths
        if abs(shortfall) <= 35:                 # within metering offset band
            return sim.power_w(), burst, shortfalls
        shortfalls.append(shortfall / 10.0)
        n = min(200, max(1, round(shortfall / w)))
        sim.press_burst("+" if shortfall > 0 else "-", n, reliable=False)
    return sim.power_w(), max_bursts, shortfalls'''

assert old in src, "pattern not found"
src = src.replace(old, new)
open('dl24m_fuzz.py', 'w', encoding='utf-8').write(src)
ast.parse(src)
print('patched: weight-scaled clicks, 1500-press floor, offset-band convergence')
