"""Add this repo's table definitions to an NC Flash or EcuFlash definition file, so the new tables show up.

Without this, NC Flash / EcuFlash only show the tables their definition file already knows about - the patch
settings are in the ROM but invisible.

usage:
  python tools/add_definitions.py <definition.xml> [--only igncut|revmatch|overrun|tc] [--cal LFJ1EE] [--source my_tables.xml]
      Adds the scalings and tables to the <rom> block for that calibration (default LFJ1EE).
      Makes a backup next to the file first (<name>.xml.<date-time>.bak), skips anything already present,
      keeps the file's formatting, and checks the result is still valid XML.
      Tables already present (same name and address) are moved to this repo's current category if it changed
      (e.g. rev-match split into Downshift Rev Match / Upshift Hold / Shared), and this repo's scalings already
      present are updated if they changed (e.g. the clutch hold delay's range).
      Entries earlier versions of these patches added and no longer use are removed: retired tables (matched by
      exact name and address, see RETIRED_TABLES), this repo's tables still at an old address, and retired scalings
      no table uses any more. Other patches' tables (e.g. a map switch) are never touched.
      --source: use your own table definitions (e.g. from porting to another calibration) instead of ncflash/lfj1ee_custom_tables.xml.
  python tools/add_definitions.py --find <folder> [--cal LFJ1EE]
      Lists the definition files in a folder (and its subfolders) that describe that calibration.

Where the definition files usually are:
  NC Flash : %APPDATA%\\NCFlash\\metadata\\lfj1ee.xml
  EcuFlash : the "rommetadata" folder in EcuFlash's install folder (search it with --find)
Close the program before running this, then reopen it.
"""
import os, re, sys, time
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCE = os.path.normpath(os.path.join(HERE, '..', 'ncflash', 'lfj1ee_custom_tables.xml'))
# Tables and scalings this project published earlier and no longer uses. They are removed from the definition when
# found with exactly this name AND address (so nothing else is touched: other patches' "(custom patch)" tables, e.g.
# traction control or a map switch, are left alone). A retired scaling is removed only if no table still uses it.
RETIRED_TABLES = {
    # pre-release downshift blip (replaced by rev-match at the same addresses)
    'Downshift Blip - Enable': 'fe300', 'Downshift Blip - Blip Pedal %': 'fe304',
    'Downshift Blip - Max Real Pedal % to Allow': 'fe308', 'Downshift Blip - Min Speed': 'fe30c',
    'Downshift Blip - Brake Switch RAM Address [hex]': 'fe310', 'Downshift Blip - Length': 'fe314',
    # pre-release ignition cut at 0xFE100 (now at 0xFE180)
    'RPM Ignition Cut - Enable': 'fe100', 'RPM Ignition Cut - Offset from Active Fuel Cut RPM': 'fe104',
    'RPM Ignition Cut - Coil Dwell While Cutting': 'fe108', 'RPM Ignition Cut - Timing Retard While Cutting': 'fe10c',
    'RPM Ignition Cut - Flat Shift Cut RPM, 0 = use offset': 'fe110',
    # overrun crackle before the lambda-vs-RPM fuel table
    'Overrun - Fuel at Strength 0 (custom patch)': 'fe82c', 'Overrun - Fuel at Strength 100 (custom patch)': 'fe830',
    'Overrun - Lambda during burst (custom patch)': 'fe82c', 'Overrun - Strength, 0 = mild 100 = strong (custom patch)': 'fe804',
    # traction control v1 (rev-rise detection, 0.9.29-0.9.30); v2 uses wheel slip and reuses some of these addresses
    'TC - Max Accel with grip, km/h per s (custom patch)': 'fe384', 'TC - Min RPM Rise Rate (floor) (custom patch)': 'fe3b8',
    'TC - Call Time (do not change) (custom patch)': 'fe388', 'TC - Filter Alpha (lower = smoother, slower) (custom patch)': 'fe38c',
    'TC - Min Speed km/h (custom patch)': 'fe390', 'TC - Cut Hold Time, calls (limit 60) (custom patch)': 'fe39c',
    'TC - Cut Hold after slip ends, calls ~5.5 ms (limit 60) (custom patch)': 'fe39c',
    'TC - Max Gear Age, calls (limit 127) (custom patch)': 'fe39e',
    'TC - RPM per km/h, 1st to 6th, 0 = TC off in that gear (custom patch)': 'fe3a0',
    # traction control v3 (open-loop scaled intervention, 0.9.42-0.9.43); v4 is closed-loop PID (Full Slip / Ease Off
    # Rate replaced by Kp at fe38c, Ki at fe3b4, Kd at fe3b8)
    'TC - Full Intervention at Slip, x the allowed slip over it (custom patch)': 'fe3a8',
    'TC - Ease Off Rate, level steps per call (255 = full) (custom patch)': 'fe3a2',
    # rev-match up to 0.9.54: one RPM-per-km/h number per gear; now final drive x gear ratio x constant (0xFD000)
    'Rev Match - RPM per km/h, 1st to 6th, 0 = no gear (custom patch)': 'fe328',
    # rotational idle: withdrawn, it did not work on the car
    'Rotational Idle - Enable (custom patch)': 'ff580',
    'Rotational Idle - Period, cut every N firing events (custom patch)': 'ff584',
    'Rotational Idle - Cylinders per cut (custom patch)': 'ff588',
    'Rotational Idle - Target RPM (custom patch)': 'ff58c',
    'Rotational Idle - Max RPM (custom patch)': 'ff590',
    'Rotational Idle - Max Pedal (custom patch)': 'ff594',
    'Rotational Idle - Max Speed (custom patch)': 'ff598',
    'Rotational Idle - Min Coolant Temp (custom patch)': 'ff59c',
    'Rotational Idle - Air Pedal (custom patch)': 'ff5a4',
    'Rotational Idle - Max Time, s (custom patch)': 'ff5b0',
    # clutch-slip protection (dropped)
    'Clutch Slip - Enable (custom patch)': 'fd200',
    'Clutch Slip - Only Above Rear Wheel Speed (custom patch)': 'fd204',
    'Clutch Slip - Slip Threshold, RPM Above The Wheels (custom patch)': 'fd208',
    'Clutch Slip - Confirm Time, calls (custom patch)': 'fd20c',
    'Clutch Slip - Delay After Clutch Up, calls (custom patch)': 'fd210',
    'Clutch Slip - Pedal Cut While Slipping % (custom patch)': 'fd214',
    # rev-match's own blip / hold / anti-stall and its 3-brake-taps switch (the shift controller does them),
    # and the overrun crackle (drive control's Ford burble takes its place)
    'Rev Match - Max Hold Time, calls ~5.5 ms (custom patch)': 'fe316',
    'Rev Match - Gain, % pedal per rpm error (custom patch)': 'fe318',
    'Rev Match - Damping, % per rpm change per call (custom patch)': 'fe31c',
    'Rev Match - Target Offset rpm (custom patch)': 'fe320',
    'Rev Match - On/Off Switch Enable, stopped + clutch down + 3 brake taps (custom patch)': 'fe364',
    'Rev Match - On/Off Switch Tap Window (custom patch)': 'fe374',
    'Rev Match - On/Off Switch Confirm RPM, switched on (custom patch)': 'fe36c',
    'Rev Match - On/Off Switch Confirm RPM, switched off (custom patch)': 'fe370',
    'Rev Match - On/Off Switch Confirm Time, 0 = none (custom patch)': 'fe376',
    'Rev Match - Upshift Target Offset rpm (custom patch)': 'fe344',
    'Anti-Stall - RPM (keep below idle target) (custom patch)': 'fe354',
    'Anti-Stall - Gain, % pedal per rpm below (custom patch)': 'fe358',
    'Anti-Stall - Max Pedal % (limit 20) (custom patch)': 'fe35c',
    'Overrun - Enable (custom patch)': 'ff000',
    'Overrun - Strength (spark aggressiveness), 0 = mild 100 = aggressive (custom patch)': 'ff004',
    'Overrun - Duration after lift-off (custom patch)': 'ff008',
    'Overrun - Min RPM (custom patch)': 'ff00c',
    'Overrun - Max RPM (custom patch)': 'ff010',
    'Overrun - Min Speed (custom patch)': 'ff014',
    'Overrun - Min Coolant Temp (custom patch)': 'ff018',
    'Overrun - Arm: pedal above this before lift-off (custom patch)': 'ff01c',
    'Overrun - Closed pedal: at or below this counts as lifted (custom patch)': 'ff020',
    'Overrun - Clutch pressed: allow below this speed, 0 = never (custom patch)': 'ff02c',
    'Overrun - Retard at Strength 0 (custom patch)': 'ff024',
    'Overrun - Retard at Strength 100 (custom patch)': 'ff028',
    'Overrun - Lambda table RPM points, 4 (custom patch)': 'ff040',
    'Overrun - Lambda during burst at those RPM points, 4 (custom patch)': 'ff050',
    'Overrun - Task calls per second (timing calibration) (custom patch)': 'ff034',
    'Overrun - Sport Mode Only: TCS off, or DSC pressed twice quickly (custom patch)': 'ff060',
    'Overrun - Sport Mode Toggle Window, s (custom patch)': 'ff064',
    'Overrun - TCS Off RAM Address [hex] (custom patch)': 'ff068',
    'Overrun - TCS Off Mask, Value [hex] (custom patch)': 'ff06c',
}
RETIRED_SCALINGS = {'blip_len', 'igncut_flatrpm', 'ov_fuel', 'tc_accel', 'tc_alpha', 'tc_dt', 'tc_rate', 'tc_full', 'tc_decay', 'rm_k',
                    'ri_period', 'ri_ncut', 'ri_rpm', 'ri_ped', 'ri_kmh', 'ri_ect', 'ri_maxt'}
GROUPS = {'igncut': ('Engine Limiter - RPM Ignition Cut', 'Engine Limiter - Overheat Protection'),
          'revmatch': ('DBW - Downshift Rev Match', 'DBW - Upshift Hold', 'DBW - Rev Match / Upshift Hold - Shared',
                       'DBW - Anti-Stall', 'DBW - Clutch Slip Protection'),
          'overrun': ('Spark - Overrun Crackle',),
          'rotidle': ('Spark - Rotational Idle',),
          'tc': ('Traction Control - Spark Cut',)}


def for_calibration(cal, rev=True, ov=True, tc=True, source=SOURCE):
    """the patch table definitions for another calibration: the LFJ1EE ones (the patch areas are at the same addresses on
    every calibration), without the tables of patches that calibration can't have. Built from the current file every
    time, so a ported calibration gets every table the LFJ1EE one has."""
    txt = open(source, encoding='utf-8-sig').read().replace('(NC Flash / EcuFlash metadata format, LFJ1EE)',
                                                             f'(NC Flash / EcuFlash metadata format, {cal})')
    drop = [k for k, on in (('DBW - ', rev), ('Overrun - ', ov), ('Traction Control - ', tc)) if not on]
    if cal.upper() != 'LFJ1EE': drop += ['address="fd0f0"', 'name="tc_tqen"']   # the torque-limit prototype is LFJ1EE only
    return '\n'.join(l for l in txt.splitlines() if not any(d in l for d in drop)) + '\n'


def read_source(only, source=SOURCE):
    src = open(source, encoding='utf-8-sig').read()
    lines = [l.strip() for l in src.splitlines()]
    cats = [c for g, cs in GROUPS.items() if only in (None, g) for c in cs]
    tables, i = [], 0
    while i < len(lines):                       # a table with axes spans lines up to its </table>: kept as one line
        l = lines[i]; i += 1
        if not l.startswith('<table'): continue
        if not l.rstrip().endswith('/>'):
            while i < len(lines) and not lines[i - 1].startswith('</table>'): l += ' ' + lines[i]; i += 1
        if re.search(r'<table\b[^>]*\bcategory="([^"]*)"', l) and re.search(r'<table\b[^>]*\bcategory="([^"]*)"', l).group(1) in cats:
            tables.append(l)
    used = {s for t in tables for s in re.findall(r'scaling="([^"]+)"', t)}
    scalings = [l for l in lines if l.startswith('<scaling') and re.search(r'name="([^"]+)"', l).group(1) in used]
    assert tables and len(scalings) == len(used), 'source definitions incomplete'
    return scalings, tables


def rom_block(text, cal):
    """(start, end) of the <rom>...</rom> block whose internalidstring is cal"""
    for m in re.finditer(r'<rom\b[^>]*>.*?</rom>', text, re.S):
        if re.search(r'<internalidstring>\s*' + re.escape(cal) + r'\s*</internalidstring>', m.group(0)):
            return m.start(), m.end()
    return None


def find(folder, cal):
    hits = []
    for root, _, files in os.walk(folder):
        for f in files:
            if f.lower().endswith('.xml'):
                p = os.path.join(root, f)
                try:
                    t = open(p, encoding='utf-8-sig', errors='replace').read()
                except OSError:
                    continue
                if rom_block(t, cal):
                    hits.append(p)
    return hits


def add(path, cal, only, source=SOURCE):
    raw = open(path, 'rb').read()
    bom = raw.startswith(b'\xef\xbb\xbf')
    text = raw.decode('utf-8-sig')
    nl = '\r\n' if '\r\n' in text else '\n'
    blk = rom_block(text, cal)
    if not blk:
        sys.exit(f'{path} has no <rom> block with <internalidstring>{cal}</internalidstring> - wrong file? '
                 f'Use --find to locate the right one.')
    start, end = blk
    block = text[start:end]
    scalings, tables = read_source(only, source)
    attr = lambda t, k: re.search(k + r'="([^"]+)"', t).group(1)
    # remove what earlier versions of these patches added and is no longer used:
    #  - retired tables (exact name and address), and this repo's current tables found at an OLD address
    #  - a table of a patch category this source has, that the patch no longer has (renamed or dropped)
    #  - a table at the right address but with another shape (value count, axes): taken out here, added again below
    cur_addr = {attr(t, 'name'): attr(t, 'address').lower() for t in tables}
    active = {attr(t, 'category') for t in tables}
    def shape(x):
        e = ET.fromstring(x)
        return (e.get('type'), e.get('elements'), e.get('scaling'),
                tuple((c.get('type'), (c.get('address') or '').lower(), c.get('elements'), c.get('scaling')) for c in e.findall('table')))
    want = {attr(t, 'name'): shape(t) for t in tables}
    def whole(s, e, tag):
        if tag.rstrip().endswith('/>'): return block[s:e]
        close = block.find('</table>', e)
        return block[s:close + len('</table>')] if close >= 0 else None
    removed = []
    for m in reversed(list(re.finditer(r'<table\b[^>]*>', block))):
        tag = m.group(0)
        n, a = re.search(r'\bname="([^"]+)"', tag), re.search(r'\baddress="([0-9a-fA-F]+)"', tag)
        if not (n and a): continue
        nm, ad = n.group(1), a.group(1).lower()
        c = re.search(r'\bcategory="([^"]*)"', tag)
        stale = c is not None and c.group(1) in active and nm not in cur_addr
        if nm in want and cur_addr[nm] == ad:
            w = whole(m.start(), m.end(), tag)
            try: reshaped = w is not None and shape(w) != want[nm]
            except ET.ParseError: reshaped = True
        else:
            reshaped = False
        if not (RETIRED_TABLES.get(nm) == ad or (nm in cur_addr and cur_addr[nm] != ad) or stale or reshaped): continue
        s, e = m.start(), m.end()
        if not tag.rstrip().endswith('/>'):                     # <table ...> ... </table>
            close = block.find('</table>', e)
            if close < 0: continue
            e = close + len('</table>')
        s = block.rfind('\n', 0, s) + 1 if block[block.rfind('\n', 0, s) + 1:s].strip() == '' else s
        if block[e:].startswith('\r\n'): e += 2
        elif block[e:].startswith('\n'): e += 1
        block = block[:s] + block[e:]
        removed.append(f'{nm} (0x{ad})')
    have_tb = {}
    for t in re.findall(r'<table\b[^>]*>', block):
        n, a = re.search(r'\bname="([^"]+)"', t), re.search(r'\baddress="([0-9a-fA-F]+)"', t)
        if n and a: have_tb[n.group(1)] = a.group(1).lower()
    #  - retired scalings no table uses any more
    rest = text[:start] + block + text[end:]
    used_sc = set(re.findall(r'<table\b[^>]*\bscaling="([^"]+)"', rest))
    for nm in sorted(RETIRED_SCALINGS - used_sc):
        m = re.search(r'[ \t]*<scaling\b[^>]*\bname="' + re.escape(nm) + r'"[^>]*/>\r?\n?', block)
        if m:
            block = block[:m.start()] + block[m.end():]
            removed.append(f'scaling {nm}')
    have_sc = set(re.findall(r'<scaling\b[^>]*\bname="([^"]+)"', text[:start] + block + text[end:]))
    # tables already present at the same address but filed under an older category: move them to the current one
    recat = []
    for t in tables:
        nm = attr(t, 'name')
        if nm not in have_tb: continue
        want = attr(t, 'category')
        m = re.search(r'<table\b[^>]*\bname="' + re.escape(nm) + r'"[^>]*>', block)
        cur = re.search(r'\bcategory="([^"]*)"', m.group(0))
        if cur and cur.group(1) != want:
            block = block[:m.start()] + m.group(0).replace(cur.group(0), f'category="{want}"', 1) + block[m.end():]
            recat.append(f'{nm}: {cur.group(1)} -> {want}')
    # this repo's scalings already present but from an older version (e.g. a new range or units): bring them up to date
    rescale = []
    for s in scalings:
        nm = attr(s, 'name')
        m = re.search(r'<scaling\b[^>]*\bname="' + re.escape(nm) + r'"[^>]*/>', block)
        if m and ' '.join(m.group(0).split()) != ' '.join(s.split()):
            block = block[:m.start()] + s + block[m.end():]
            rescale.append(nm)
    new_sc = [s for s in scalings if attr(s, 'name') not in have_sc]
    new_tb = [t for t in tables if attr(t, 'name') not in have_tb]
    clash = [t for t in new_tb if re.search(r'address="([0-9a-fA-F]+)"', t).group(1).lower()
             in {a.lower() for a in re.findall(r'<table\b[^>]*\baddress="([0-9a-fA-F]+)"', block)}]
    if clash:
        sys.exit('these addresses are already used by other tables in the definition - check before adding:\n  ' + '\n  '.join(clash))
    if not new_sc and not new_tb and not recat and not rescale and not removed:
        print('nothing to change - all tables are already in the definition and up to date; nothing old to remove'); return
    # indentation: copy the indent of the existing <romid> line, and use one level deeper for children
    m = re.search(r'([ \t]*)<romid>', block)
    ind = m.group(1) if m else '    '
    romid_end = block.find('</romid>')
    if romid_end < 0:
        sys.exit('no </romid> in the <rom> block - unexpected format')
    romid_end = block.find('>', romid_end) + 1
    sc_text = ''.join(nl + ind + s for s in new_sc)
    tb_text = ''.join(ind + t + nl for t in new_tb)
    close = block.rfind('</rom>')
    line_start = block.rfind('\n', 0, close) + 1
    new_block = block[:romid_end] + sc_text + block[romid_end:line_start] + tb_text + block[line_start:]
    out = text[:start] + new_block + text[end:]
    ET.fromstring(out.encode('utf-8'))                          # still valid XML?
    backup = path + time.strftime('.%Y%m%d-%H%M%S.bak')     # not .xml, so NC Flash / EcuFlash don't load it as a definition
    open(backup, 'wb').write(raw)
    open(path, 'wb').write((b'\xef\xbb\xbf' if bom else b'') + out.encode('utf-8'))
    print(f'backup: {backup}')
    print(f'added {len(new_sc)} scalings and {len(new_tb)} tables to {path}')
    if removed:
        print(f'removed {len(removed)} old entries from earlier versions that are no longer used:')
        for r in removed: print('   ', r)
    if rescale:
        print(f'updated {len(rescale)} existing scalings to the current version: ' + ', '.join(rescale))
    if recat:
        print(f'moved {len(recat)} existing tables to their current category:')
        for r in recat: print('   ', r)
    for t in new_tb:
        print('   ', re.search(r'category="([^"]+)"', t).group(1), '/', re.search(r'name="([^"]+)"', t).group(1))
    print('Reopen NC Flash / EcuFlash and open your patched ROM to see them.')


def main():
    a = sys.argv[1:]
    if not a:
        sys.exit(__doc__)
    cal = a[a.index('--cal') + 1] if '--cal' in a else 'LFJ1EE'
    only = a[a.index('--only') + 1] if '--only' in a else None
    if only not in (None, *GROUPS):
        sys.exit('--only must be igncut, revmatch, overrun or tc')
    if a[0] == '--find':
        hits = find(a[1], cal)
        print('\n'.join(hits) if hits else f'no definition for {cal} found under {a[1]}')
        return
    source = a[a.index('--source') + 1] if '--source' in a else SOURCE
    add(a[0], cal, only, source)


if __name__ == '__main__':
    main()
