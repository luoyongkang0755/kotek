from pathlib import Path
from zipfile import ZipFile
from lxml import etree

source = Path('/home/trs/下载/Research_Progress_2026-11-26_Final.pptx')
target = Path('/home/trs/kotek_ws/outputs/Research_Progress_2026-11-26_Revised.pptx')
ns = {'a': 'http://schemas.openxmlformats.org/drawingml/2006/main'}
changes = {
    2: {
        'Research plan completed': 'Research plan from the previous meeting',
    },
    3: {
        'Four completed tasks': 'Progress to date',
        'Reproduced simulated robot motions autonomously.': 'Completed two-box simulation, bag recording and independent sim replay.',
        'Purpose: establish a repeatable platform for magnetic interaction experiments.': 'Real-arm replay trials started; full hardware task validation is pending.',
    },
    7: {
        'Autonomous Motion Reproduction': 'Trajectory Recording and Replay',
        '[Insert Video: Autonomous Reproduction of Simulated Robot Motion]': '[Insert Video: Two-Box Pick-and-Place Simulation / Replay]',
        'Completed': 'Simulation validated',
        'Simulated motion reproduced autonomously.': 'Two-box pick/place and full 456 s replay passed; base parked.',
        'Next checks': 'Hardware validation pending',
        'Repeatability': 'Bag 07 staged on station; opening capped at 65 mm.',
        'Tracking error': 'Initial real-arm trials: full task not yet validated.',
        'Safe stopping': 'Resolve teleop/network issues before further trials.',
    },
    8: {
        'Check dual-magnet assembly, magnet retention and gripper fit.': 'Confirm magnet retention, gripper fit and initial object placement.',
        'Verify safe loads and run the existing trajectory on a steel plate.': 'Validate real-arm tracking and stop response before plate trials.',
        'Repeat 3–5 trials under the same initial conditions, if safe.': 'After hardware validation, repeat 3–5 trials with fixed initial conditions.',
    },
}

log = []
with ZipFile(source) as zin, ZipFile(target, 'w') as zout:
    for entry in zin.infolist():
        data = zin.read(entry.filename)
        for number, replacements in changes.items():
            if entry.filename != f'ppt/slides/slide{number}.xml':
                continue
            root = etree.fromstring(data)
            seen = set()
            for paragraph in root.findall('.//a:p', ns):
                nodes = paragraph.findall('.//a:t', ns)
                old = ''.join(node.text or '' for node in nodes)
                if old in replacements:
                    nodes[0].text = replacements[old]
                    for node in nodes[1:]:
                        node.text = ''
                    seen.add(old)
                    log.append(f'Slide {number}\n- {old}\n+ {replacements[old]}\n')
            assert seen == set(replacements), (number, set(replacements) - seen)
            data = etree.tostring(root, xml_declaration=True, encoding='UTF-8', standalone=True)
        zout.writestr(entry, data)

with ZipFile(source) as original, ZipFile(target) as revised:
    assert original.namelist() == revised.namelist()
    assert revised.testzip() is None
    modified = [name for name in original.namelist() if original.read(name) != revised.read(name)]
    assert set(modified) == {f'ppt/slides/slide{n}.xml' for n in changes}
    for name in revised.namelist():
        if name.endswith('.xml'):
            etree.fromstring(revised.read(name))

target.with_suffix('.changes.txt').write_text('\n'.join(log), encoding='utf-8')
print(target)
print(f'{len(log)} text replacements; only slides {sorted(changes)} modified.')
print('All other package parts, images, slide layouts and relationships unchanged.')
