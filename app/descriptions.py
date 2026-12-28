"""What each single-value patch table does, shown in the table editor's list view. Factory tables have no descriptions in
the NC Flash definitions, so they get one built from the definition (category, units, range); any description can be
replaced by the user's own text (double-click it; saved in settings.json)."""

PATCH = {
    # ignition cut, launch control, flat-foot shift
    'RPM Ignition Cut - Enable (custom patch)': 'Turns the ignition-cut rev limiter on (1) or off (0). Launch control and flat shift use the same cut.',
    'RPM Ignition Cut - Offset from RPM Fuel Cut (custom patch)': 'Where the spark cut starts, relative to the factory RPM Fuel Cut table (negative = below it). Change the rev limit itself in RPM Fuel Cut.',
    'RPM Ignition Cut - Coil Dwell While Cutting (custom patch)': 'Coil charge time (ms) while a spark is cut. Too short to fire the plug, long enough that the coil driver sees no fault. Leave it near 0.3 ms; a higher value lets sparks through.',
    'RPM Ignition Cut - Timing Retard While Cutting (custom patch)': 'Degrees of timing taken away while the cut is active (still on the ignition-cut retard path). More retard = more heat into the exhaust.',
    'RPM Ignition Cut - Launch Control RPM, clutch in and stopped (custom patch)': 'Revs held by the ignition cut with the clutch down and the car stopped (below the split speed). 0 = launch control off.',
    'RPM Ignition Cut - Flat Shift RPM, clutch in and moving at full pedal (custom patch)': 'Revs held with the clutch down while moving and the pedal above the flat-shift minimum, for flat-foot shifts. 0 = off.',
    'RPM Ignition Cut - Launch / Flat Shift Split Speed (custom patch)': 'Below this speed the clutch-down limit is launch control; above it, flat shift.',
    'RPM Ignition Cut - Flat Shift Minimum Pedal (custom patch)': 'Flat shift only acts with the pedal above this, so a normal clutch-in coast isn\'t cut.',
    'Overheat Rev Limit - Enable (custom patch)': 'Lowers the rev limit (and launch / flat-shift points) when the coolant gets too hot. 1 = on.',
    'Overheat Rev Limit - Start Temp, limit begins above this (custom patch)': 'Coolant temperature where the rev limit starts coming down.',
    'Overheat Rev Limit - Full Temp, Limited RPM at and above this (custom patch)': 'Coolant temperature where the rev limit reaches the Limited RPM.',
    'Overheat Rev Limit - Limited RPM, min 3000 (custom patch)': 'Rev limit at and above the full temperature. Never below 3000 rpm.',
    # rev-match, upshift hold, anti-stall
    'Rev Match - Enable (custom patch)': 'Turns downshift rev-match on (1) or off (0). Clutch + brake: the throttle blips to the next gear down\'s revs (never from 2nd to 1st).',
    'Rev Match - Blip only above deceleration, km/h/s (custom patch)': 'How hard you must be braking (deceleration of the road speed) before a downshift blip, so it fires on sporty driving but not gentle town braking. 0 = blip on every braked downshift; higher needs firmer braking. Approximate - tune on the car.',
    'Rev Match - Max Output Pedal % (custom patch)': 'Most throttle rev-match or upshift hold may open (pedal %). The code never goes above 40%.',
    'Rev Match - Max Real Pedal % to Allow (custom patch)': 'Rev-match only acts with your foot (almost) off the pedal: real pedal at or below this.',
    'Rev Match - Min Speed (custom patch)': 'No rev-match below this speed.',
    'Rev Match - Brake Switch RAM Address [hex] (custom patch)': 'Where the ECU keeps the brake switch (found by NC Patcher\'s car check). Only change it for your car\'s confirmed address.',
    'Rev Match - Max Hold Time, calls ~5.5 ms (custom patch)': 'Longest a blip / hold may last per clutch press (calls of ~5.5 ms; 270 = 1.5 s). Capped at 600 in code.',
    'Rev Match - Clutch Hold Delay before it acts, ms (custom patch)': 'How long the clutch must stay down before the throttle opens. Raise it if the car jolts as you press the clutch; 0 = no delay.',
    'Rev Match - Gain, % pedal per rpm error (custom patch)': 'How hard it opens the throttle per rpm below the target. Higher = faster, but can overshoot.',
    'Rev Match - Damping, % per rpm change per call (custom patch)': 'Takes throttle away as the revs rise quickly, to stop overshoot. Raise it if the revs flare past the target.',
    'Rev Match - Target Offset rpm (custom patch)': 'Extra revs added to the downshift target (positive = blip slightly above the matched rpm).',
    'Rev Match - On/Off Switch Enable, stopped + clutch down + 3 brake taps (custom patch)': 'Lets you turn downshift rev-match on or off without a laptop: stopped, clutch down, tap the brake 3 times.',
    'Rev Match - On/Off Switch State at Start-up, 1 = on (custom patch)': 'Whether downshift rev-match starts on (1) or off (0) at every key-on.',
    'Rev Match - On/Off Switch Tap Window (custom patch)': 'Time allowed for the 3 brake taps (calls of ~5.5 ms; 364 = 2 s).',
    'Rev Match - On/Off Switch Confirm RPM, switched on (custom patch)': 'Revs briefly held to confirm the switch turned rev-match on.',
    'Rev Match - On/Off Switch Confirm RPM, switched off (custom patch)': 'Revs briefly held to confirm the switch turned rev-match off.',
    'Rev Match - On/Off Switch Confirm Time, 0 = none (custom patch)': 'How long the confirmation revs are held (calls of ~5.5 ms). 0 = no confirmation.',
    'Rev Match - Max Target RPM (custom patch)': 'Rev-match and upshift hold never aim above this rpm.',
    'Rev Match - Gearing - Final drive ratio (custom patch)': 'The diff ratio rev-match uses to know which gear you are in and what rpm the next gear needs. Starts at your ECU\'s factory value (4.100 on the NC). Change it if you have fitted a different diff, e.g. 4.300.',
    'Rev Match - Gearing - Gear ratios, 1st to 6th, 0 = no gear (custom patch)': 'Gearbox ratios rev-match uses, 1st to 6th (0 = no such gear, e.g. 6th on a 5-speed). Start at your ECU\'s factory values. Change them if you have fitted a different gearbox or gear set. Each gear\'s rpm per km/h = ratio x final drive x the 1:1 constant.',
    'Rev Match - Gearing - RPM per km/h at 1:1 (speed calibration) (custom patch)': 'Engine rpm per km/h of the ECU\'s vehicle speed at a 1:1 overall ratio (8.85 by default). Tyre size doesn\'t matter: the ECU\'s speed comes from wheel rotation too. Only change it if gear detection is off in every gear by the same %, e.g. from a log: measured rpm per km/h / (ratio x final drive).',
    'Rev Match - Upshift Hold Enable, no brake (custom patch)': 'Turns upshift hold on (1): clutch down without the brake holds the next gear up\'s revs so they don\'t drop too far.',
    'Rev Match - Upshift Target Offset rpm (custom patch)': 'Extra revs added to the upshift hold target.',
    'Anti-Stall - Enable (custom patch)': 'Adds a little throttle if the revs dip at low speed, to help stop stalls. 1 = on.',
    'Anti-Stall - RPM (keep below idle target) (custom patch)': 'Anti-stall acts below this rpm. Keep it below the idle target so it doesn\'t fight the idle control.',
    'Anti-Stall - Gain, % pedal per rpm below (custom patch)': 'Throttle added per rpm below the anti-stall RPM.',
    'Anti-Stall - Max Pedal % (limit 20) (custom patch)': 'Most throttle anti-stall may add. Never above 20% in code.',
    'Anti-Stall - Max Speed km/h (custom patch)': 'Anti-stall only works below this speed.',
    # traction control
    'TC - Enable (custom patch)': 'Turns traction control on (1) or off (0). Needs the ignition cut. When a rear wheel spins it acts in stages, gentlest first: it pulls timing, then closes the throttle, and only then drops some sparks. Never a full cut.',
    'TC - Slip Allowed, km/h (rear faster than front, per side) (custom patch)': 'Fixed part of the slip allowed: how much faster a rear wheel may turn than the front on its side before TC cuts.',
    'TC - Slip Allowed, plus % of road speed (custom patch)': 'Extra slip allowed as a share of road speed, so more slip is allowed when going faster. Raise it if TC cuts too early.',
    'TC - Min Speed, front wheels km/h (custom patch)': 'No TC below this front-wheel speed (the wheel sensors read about 0 at walking pace).',
    'TC - Min Pedal % (custom patch)': 'TC only acts above this pedal %, so it never cuts while you\'re off the throttle.',
    'TC - Min RPM (custom patch)': 'No TC below this rpm (a spark cut at low revs could stall the engine).',
    'TC - Kp, proportional gain (how hard it reacts to slip over allowed) (custom patch)': 'The main gain. The intervention rises with how far the slip is over the allowed amount: Kp 1.0 reaches full intervention when a rear is slipping about twice the allowed amount. Higher = reacts harder to the same spin.',
    'TC - Ki, integral gain per call (trims to hold the slip target) (custom patch)': 'Slowly builds extra intervention while the slip stays over the allowed amount, so it settles the slip onto the target instead of hovering above it. It winds back down the moment grip returns. 0 = no integral (pure PD). Small values (0.05-0.2) are plenty.',
    'TC - Kd, derivative gain (reacts to how fast slip builds; faster release) (custom patch)': 'Reacts to how fast the slip is changing: adds intervention when a wheel breaks loose quickly and backs off at once when it is coming back. This is what gives the quick release instead of a slow ease-off. 0 = no derivative.',
    'TC - Timing Pull at full intervention, deg (limit 10) (custom patch)': 'Stage 1, the first and smoothest thing TC does: the timing taken out builds up to this as the intervention rises to "Throttle Closing starts", and stays there above it. Capped at 10 deg in code.',
    'TC - Throttle Closing starts at intervention % (custom patch)': 'Stage 2: above this intervention level (with the timing pull already full) TC starts closing the throttle, reaching the full Throttle Reduction at "Spark Cuts start". Never above Spark Cuts start (it\'s pulled down to it). Default 30%.',
    'TC - Spark Cuts start at intervention % (custom patch)': 'Stage 3, the last resort: above this intervention level (timing and throttle already full) TC also drops sparks, more often as the slip grows, up to 1 call in 2: never two in a row, never a full cut. Default 65%.',
    'TC - Throttle Reduction at full intervention, % (limit 50) (custom patch)': 'How much the throttle is closed once stage 2 is complete (the engine-side pedal is scaled down). 0 = TC never touches the throttle. Capped at 50% in code.',
    'TC - Max Intervention Time, calls ~5.5 ms (custom patch)': 'Safety backstop: TC never intervenes longer than this without a break (180 calls is about 1 s), for example if a wheel sensor fails.',
    'TC - Rest after Max Intervention Time, calls ~5.5 ms (custom patch)': 'After the Max Intervention Time, no intervention at all for this long (30 calls is about 165 ms).',
    'TC - Lockout after Clutch Release, calls (custom patch)': 'No TC for this long after the clutch comes up (calls of ~5.5 ms; 20 is about 0.1 s).',
    # overrun crackle
    'Overrun - Enable (custom patch)': 'Turns the timed overrun crackle on (1) or off (0).',
    'Overrun - Strength (spark aggressiveness), 0 = mild 100 = aggressive (custom patch)': 'How much the timing is retarded during a burst: between "Retard at Strength 0" and "Retard at Strength 100".',
    'Overrun - Duration after lift-off (custom patch)': 'How long each burst lasts after you lift off, in seconds (max 5).',
    'Overrun - Min RPM (custom patch)': 'No crackle below this rpm.',
    'Overrun - Max RPM (custom patch)': 'No crackle above this rpm.',
    'Overrun - Min Speed (custom patch)': 'No crackle below this speed (0 = any speed).',
    'Overrun - Min Coolant Temp (custom patch)': 'No crackle until the engine is at least this warm.',
    'Overrun - Arm: pedal above this before lift-off (custom patch)': 'A burst only happens after the pedal has been above this, so a gentle lift doesn\'t crackle.',
    'Overrun - Closed pedal: at or below this counts as lifted (custom patch)': 'Pedal at or below this counts as off the throttle.',
    'Overrun - Clutch pressed: allow below this speed, 0 = never (custom patch)': 'Allows crackle with the clutch down below this speed; 0 = the clutch always stops it.',
    'Overrun - Retard at Strength 0 (custom patch)': 'Timing retard during a burst at Strength 0 (mild).',
    'Overrun - Retard at Strength 100 (custom patch)': 'Timing retard during a burst at Strength 100 (aggressive). Max 45 degrees.',
    'Overrun - Task calls per second (timing calibration) (custom patch)': 'How often the overrun code runs, used to time the burst. Leave it unless a burst lasts the wrong time on the car.',
    'Overrun - Sport Mode Only: TCS off, or DSC pressed twice quickly (custom patch)': '1 = crackle only with TCS off, or after pressing DSC off then on quickly (sport mode).',
    'Overrun - Sport Mode Toggle Window, s (custom patch)': 'How quickly DSC must be pressed off then on again to toggle sport mode.',
    'Overrun - TCS Off RAM Address [hex] (custom patch)': 'Where the ECU keeps the TCS on/off state (found by NC Patcher\'s TCS check in tab 1).',
}


def auto(t):
    """a description built from the definition, for tables without one"""
    s = t.scaling
    rng = f', range {s.min:g} to {s.max:g}' if s.min is not None and s.max is not None else ''
    return f'{"Patch" if "(custom patch" in t.name else "Factory"} value ({t.category or "no category"}): {s.units or "no units given"}{rng}. Double-click to add your own description.'


def for_table(t, notes):
    return notes.get(t.name) or PATCH.get(t.name) or auto(t)


# What each patch does, shown at the top of its folder on the patch tab (PC) and its card (phone). Keyed by section key.
# Add-ons add their own text to EXTRA when they load.
SECTIONS = {
    'g_drive': 'One patch for how the car drives, launches and shifts: the ignition-cut rev limiter, launch control and '
               'flat-foot shift, the Ford-style shift controller (blip, hold, anti-stall, idle creep), launch pops, drive '
               'control, torque reserve, engine care, OBD live data, the live switches and the 95 / 99 octane maps. Untick this box to '
               'take all of it out; untick a single option below to leave just that one out.',
    'g_tc': 'Traction control, with its launch profile and the torque-demand pedal prototype.',
    'g_live': 'Extras switched from the Live tab of the apps (fuel cutoff, ghost cam, radiator fan), and extra datalog values. They need OBD live data '
              '(in Drivability, Launch Control and Multimap).',
    'g_flames': 'Exhaust flames, only for a car with NO catalytic converter.',
    'g_injl': 'Injector learning: the ECU learns IPW Base and dead time while you drive; read it back with NC Patcher.',
    'igncut': 'Rev limiter that cuts the spark instead of the fuel, so it holds the revs crisply. The same cut gives launch '
              'control (clutch down, car stopped) and flat-foot shift (clutch down, moving, foot flat), and can lower the '
              'limit when the engine runs hot.',
    'revmatch': 'The shift controller (Ford style). Clutch and brake on a downshift: it blips the throttle to the revs the next '
                'gear down needs. Clutch without the brake on an upshift: it holds the revs for the next gear up. Anti-stall '
                'adds a little throttle if the revs dip at low speed.',
    'overrun': 'Withdrawn: drive control\'s Ford burble takes its place. Saving takes it out of the file.',
    'rotidle': 'Withdrawn. Saving takes it out of the file.',
    'tc': 'Traction control: when a rear wheel spins faster than the front, it pulls timing, then closes the throttle, '
          'and only then drops some sparks. Never a full cut.',
    'obd': 'Adds extra live values the datalogger can read while you drive: wheel speeds, the clutch and brake switches, '
           'throttle added by the patches, and what each patch is doing.',
    'fsx_brap': 'DSG-style "brap" on each flat-foot shift: the cut crackles as you change gear with your foot down.',
    'fsx_smart': 'Smart flat-foot shift: cuts at the revs the next gear needs, so the revs match when the clutch comes up.',
    'lcpop': 'VW / Audi style launch control: holds the launch revs steady by firing a few cylinders and skipping a few, '
             'many times a second, with late sparks. The unburnt fuel pops in the exhaust.',
    'livesw': 'Turn patches on and off, and change some settings, from the Live tab of the apps while the car runs, with no '
              'reflash.',
    'multimap': 'Two sets of fuel and timing maps in the file, for 95 and 99 octane fuel. Pick one from the Live tab.',
    'shiftctl': 'Its settings: how strongly it blips and holds, how it catches a stall, and the flat-foot upshift.',
    'heatguard': 'A shared time limit for pops, burble, brap and flames: after 10 s in a row it stops them until the exhaust has '
                 'had a rest. The rev limiter, launch control and flat shift keep working.',
    'flames': 'Flames out of the exhaust for cars with NO catalytic converter: on lift-off, and standing still with the '
              'Show button. Clean blue or long orange. Standing flames need rev-match (it brings the shift controller).',
}
EXTRA = {}

# Patches that can't both be in one file: (section key, app variable) twice, and why. Ticking one unticks the other.
CONFLICTS = []
TITLES = {'lcpop': 'launch pops', 'flames': 'flames', 'overrun': 'overrun crackle'}


def what(key, have=None):
    """what the patch does, plus which patch it can't be used with (only patches in `have`, if given)"""
    text = EXTRA.get(key) or SECTIONS.get(key) or ''
    for (a, _), (b, _), why in CONFLICTS:
        if key in (a, b):
            other = b if key == a else a
            if have is not None and other not in have: continue
            text += f' Can\'t be used together with {TITLES[other]} ({why}).'
    return text.strip()
