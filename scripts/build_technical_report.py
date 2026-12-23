#!/usr/bin/env python3
"""Build the official Ain Shams University MCT443s Technical Report (.docx + .pdf)
starting directly from `Cover Page Template.docx` so the official university crest logo,
cover header layout, and roster table formatting are preserved cleanly.

Outputs:
  - docs/report/MCT443s_Team10_Technical_Report.docx
  - docs/report/MCT443s_Team10_Technical_Report.pdf (via LibreOffice)
"""

from __future__ import annotations

import io
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET
import zipfile
from PIL import Image

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TEMPLATE_DOCX = os.path.join(REPO_ROOT, 'Cover Page Template.docx')
OUT_DIR = os.path.join(REPO_ROOT, 'docs', 'report')
OUT_DOCX = os.path.join(OUT_DIR, 'MCT443s_Team10_Technical_Report.docx')

W_NS = 'http://schemas.openxmlformats.org/wordprocessingml/2006/main'
R_NS = 'http://schemas.openxmlformats.org/officeDocument/2006/relationships'
WP_NS = 'http://schemas.openxmlformats.org/drawingml/2006/wordprocessingDrawing'
A_NS = 'http://schemas.openxmlformats.org/drawingml/2006/main'
PIC_NS = 'http://schemas.openxmlformats.org/drawingml/2006/picture'
REL_NS = 'http://schemas.openxmlformats.org/package/2006/relationships'
CT_NS = 'http://schemas.openxmlformats.org/package/2006/content-types'

for prefix, uri in [
    ('w', W_NS), ('r', R_NS), ('wp', WP_NS), ('a', A_NS), ('pic', PIC_NS),
]:
    ET.register_namespace(prefix, uri)

TEAM_10 = [
    ('Youssef Ismail Abdelwahed', '2201046'),
    ('Zeina Hesham Zakareia', '2101982'),
    ('Hana Ramy Mohamed', '2201432'),
    ('Catherine Safwat Anwar', '2201044'),
    ('Farah Amr Aly Meselhy', '2200172'),
    ('Mina Abdelnour Anis', '2101868'),
    ('Yousef Mohamed AbdelMotaleb', '2200332'),
    ('Omar Ayman Attia', '2200094'),
]


def wtag(name: str) -> str:
    return f'{{{W_NS}}}{name}'


def _el(ns_tag: str, attrib: dict | None = None, text: str | None = None) -> ET.Element:
    e = ET.Element(ns_tag, attrib or {})
    if text is not None:
        e.text = text
    return e


def _sub(parent: ET.Element, ns_tag: str, attrib: dict | None = None, text: str | None = None) -> ET.Element:
    e = ET.SubElement(parent, ns_tag, attrib or {})
    if text is not None:
        e.text = text
    return e


def _rpr(size_half_pt: int = 20, bold: bool = False, italic: bool = False,
         color: str = '1E293B', font: str = 'Calibri') -> ET.Element:
    rpr = _el(wtag('rPr'))
    _sub(rpr, wtag('rFonts'), {wtag('ascii'): font, wtag('hAnsi'): font, wtag('cs'): font})
    if bold:
        _sub(rpr, wtag('b'))
    if italic:
        _sub(rpr, wtag('i'))
    _sub(rpr, wtag('color'), {wtag('val'): color})
    _sub(rpr, wtag('sz'), {wtag('val'): str(size_half_pt)})
    _sub(rpr, wtag('szCs'), {wtag('val'): str(size_half_pt)})
    return rpr


def make_para(runs: list[tuple[str, dict]] | str, *, align: str = 'left',
              space_before: int = 40, space_after: int = 90, line: int = 252,
              keep_next: bool = False, page_break_before: bool = False,
              shading: str | None = None, left_border: str | None = None,
              bottom_border: str | None = None, indent_left: int = 0) -> ET.Element:
    p = _el(wtag('p'))
    ppr = _sub(p, wtag('pPr'))
    if keep_next:
        _sub(ppr, wtag('keepNext'))
    if page_break_before:
        _sub(ppr, wtag('pageBreakBefore'))
    if align != 'left':
        _sub(ppr, wtag('jc'), {wtag('val'): align})
    _sub(ppr, wtag('spacing'), {
        wtag('before'): str(space_before),
        wtag('after'): str(space_after),
        wtag('line'): str(line),
        wtag('lineRule'): 'auto',
    })
    if indent_left:
        _sub(ppr, wtag('ind'), {wtag('left'): str(indent_left)})
    if shading:
        _sub(ppr, wtag('shd'), {wtag('val'): 'clear', wtag('color'): 'auto', wtag('fill'): shading})
    if left_border or bottom_border:
        pbdr = _sub(ppr, wtag('pBdr'))
        if left_border:
            _sub(pbdr, wtag('left'), {wtag('val'): 'single', wtag('sz'): '18', wtag('space'): '8', wtag('color'): left_border})
        if bottom_border:
            _sub(pbdr, wtag('bottom'), {wtag('val'): 'single', wtag('sz'): '8', wtag('space'): '3', wtag('color'): bottom_border})

    if isinstance(runs, str):
        runs = [(runs, {})]
    for txt, style in runs:
        r = _sub(p, wtag('r'))
        r.append(_rpr(
            size_half_pt=style.get('sz', 20),
            bold=style.get('bold', False),
            italic=style.get('italic', False),
            color=style.get('color', '1E293B'),
            font=style.get('font', 'Calibri'),
        ))
        # Preserve leading/trailing spaces & support explicit newlines
        parts = txt.split('\n')
        for idx, part in enumerate(parts):
            if idx > 0:
                _sub(r, wtag('br'))
            t = _sub(r, wtag('t'), {'{http://www.w3.org/XML/1998/namespace}space': 'preserve'}, part)
    return p


def make_h1(text: str, page_break: bool = False) -> ET.Element:
    return make_para(
        [(text, {'sz': 26, 'bold': True, 'color': '0F3D75'})],
        space_before=180, space_after=80, keep_next=True,
        page_break_before=page_break, bottom_border='0F3D75',
    )


def make_h2(text: str) -> ET.Element:
    return make_para(
        [(text, {'sz': 22, 'bold': True, 'color': '1D4ED8'})],
        space_before=130, space_after=55, keep_next=True,
    )


def make_bullet(lead: str, body: str) -> ET.Element:
    runs = [('•  ', {'bold': True, 'color': '0F3D75', 'sz': 19})]
    if lead:
        runs.append((lead + ' ', {'bold': True, 'color': '0F172A', 'sz': 19}))
    runs.append((body, {'sz': 19, 'color': '1E293B'}))
    return make_para(runs, space_before=20, space_after=45, line=242, indent_left=260)


def make_equation(eq_text: str, label: str = '') -> ET.Element:
    runs = [(eq_text, {'font': 'DejaVu Serif', 'sz': 19, 'italic': True, 'color': '0F172A'})]
    if label:
        runs.append((f'    {label}', {'font': 'Calibri', 'sz': 18, 'italic': False, 'color': '475569'}))
    return make_para(
        runs, align='center', space_before=55, space_after=65,
        shading='F1F5F9', left_border='1D4ED8', indent_left=160,
    )


def make_callout(title: str, body: str, fill: str = 'EFF6FF', border: str = '1D4ED8') -> ET.Element:
    return make_para(
        [(title + ': ', {'bold': True, 'sz': 18, 'color': '0F3D75'}),
         (body, {'sz': 18, 'color': '1E293B'})],
        space_before=60, space_after=85, line=240,
        shading=fill, left_border=border, indent_left=120,
    )


def make_table(headers: list[str], rows: list[list[str]], col_widths_dxa: list[int],
               font_sz: int = 17, center_cols: set[int] | None = None) -> ET.Element:
    center_cols = center_cols or set()
    tbl = _el(wtag('tbl'))
    tbl_pr = _sub(tbl, wtag('tblPr'))
    _sub(tbl_pr, wtag('tblW'), {wtag('w'): str(sum(col_widths_dxa)), wtag('type'): 'dxa'})
    _sub(tbl_pr, wtag('jc'), {wtag('val'): 'center'})
    _sub(tbl_pr, wtag('tblLayout'), {wtag('type'): 'fixed'})
    borders = _sub(tbl_pr, wtag('tblBorders'))
    for side in ('top', 'bottom', 'insideH'):
        _sub(borders, wtag(side), {wtag('val'): 'single', wtag('sz'): '6', wtag('space'): '0', wtag('color'): 'CBD5E1'})
    for side in ('left', 'right', 'insideV'):
        _sub(borders, wtag(side), {wtag('val'): 'single', wtag('sz'): '4', wtag('space'): '0', wtag('color'): 'E2E8F0'})
    cell_mar = _sub(tbl_pr, wtag('tblCellMar'))
    for side, val in (('top', '55'), ('bottom', '55'), ('left', '85'), ('right', '85')):
        _sub(cell_mar, wtag(side), {wtag('w'): val, wtag('type'): 'dxa'})

    grid = _sub(tbl, wtag('tblGrid'))
    for w in col_widths_dxa:
        _sub(grid, wtag('gridCol'), {wtag('w'): str(w)})

    def add_row(cells: list[str], is_header: bool = False, stripe: bool = False):
        tr = _sub(tbl, wtag('tr'))
        tr_pr = _sub(tr, wtag('trPr'))
        _sub(tr_pr, wtag('cantSplit'))
        if is_header:
            _sub(tr_pr, wtag('tblHeader'))
        for ci, val in enumerate(cells):
            tc = _sub(tr, wtag('tc'))
            tc_pr = _sub(tc, wtag('tcPr'))
            _sub(tc_pr, wtag('tcW'), {wtag('w'): str(col_widths_dxa[ci]), wtag('type'): 'dxa'})
            _sub(tc_pr, wtag('vAlign'), {wtag('val'): 'center'})
            fill = '0F3D75' if is_header else ('F8FAFC' if stripe else 'FFFFFF')
            _sub(tc_pr, wtag('shd'), {wtag('val'): 'clear', wtag('color'): 'auto', wtag('fill'): fill})
            al = 'center' if (is_header or ci in center_cols) else 'left'
            if is_header:
                cell_runs = [(val, {'sz': font_sz, 'bold': True, 'color': 'FFFFFF'})]
            else:
                import re
                cell_runs = []
                for tok in re.split(r'(\*\*[^*]+\*\*|\*[^*]+\*)', val):
                    if not tok:
                        continue
                    if tok.startswith('**') and tok.endswith('**'):
                        cell_runs.append((tok[2:-2], {'sz': font_sz, 'bold': True, 'color': '0F172A'}))
                    elif tok.startswith('*') and tok.endswith('*'):
                        cell_runs.append((tok[1:-1], {'sz': font_sz, 'italic': True, 'color': '475569'}))
                    else:
                        cell_runs.append((tok, {'sz': font_sz, 'bold': False, 'color': '0F172A'}))
            tc.append(make_para(
                cell_runs or [('', {'sz': font_sz})],
                align=al, space_before=15, space_after=15, line=225,
            ))

    add_row(headers, is_header=True)
    for ri, row in enumerate(rows):
        add_row(row, is_header=False, stripe=(ri % 2 == 1))
    return tbl


class ImageRegistry:
    """Tracks embedded report figures inside word/media/ + document.xml.rels."""

    def __init__(self, start_rid: int = 20, start_img: int = 10) -> None:
        self.next_rid = start_rid
        self.next_img = start_img
        self.docpr_id = 100
        self.items: list[tuple[str, str, str]] = []  # (rid, archive_path, disk_path)

    def add_figure(self, disk_rel_path: str, width_in: float, caption: str) -> list[ET.Element]:
        abs_path = os.path.join(REPO_ROOT, disk_rel_path)
        assert os.path.isfile(abs_path), f'Missing figure: {abs_path}'
        with Image.open(abs_path) as im:
            pw, ph = im.size
        ext = os.path.splitext(abs_path)[1].lower().lstrip('.')
        rid = f'rId{self.next_rid}'
        self.next_rid += 1
        media_name = f'media/report_fig_{self.next_img}.{ext}'
        self.next_img += 1
        self.docpr_id += 1
        self.items.append((rid, f'word/{media_name}', abs_path))

        cx = int(width_in * 914400)
        cy = int(cx * (ph / pw))

        # Paragraph with inline drawing
        p_img = _el(wtag('p'))
        ppr = _sub(p_img, wtag('pPr'))
        _sub(ppr, wtag('keepNext'))
        _sub(ppr, wtag('jc'), {wtag('val'): 'center'})
        _sub(ppr, wtag('spacing'), {wtag('before'): '80', wtag('after'): '35'})
        r = _sub(p_img, wtag('r'))
        drawing = _sub(r, wtag('drawing'))
        inline = _sub(drawing, f'{{{WP_NS}}}inline', {'distT': '0', 'distB': '0', 'distL': '0', 'distR': '0'})
        _sub(inline, f'{{{WP_NS}}}extent', {'cx': str(cx), 'cy': str(cy)})
        _sub(inline, f'{{{WP_NS}}}effectExtent', {'l': '0', 't': '0', 'r': '0', 'b': '0'})
        _sub(inline, f'{{{WP_NS}}}docPr', {'id': str(self.docpr_id), 'name': f'Figure {self.docpr_id}'})
        _sub(inline, f'{{{WP_NS}}}cNvGraphicFramePr')
        graphic = _sub(inline, f'{{{A_NS}}}graphic')
        gdata = _sub(graphic, f'{{{A_NS}}}graphicData', {'uri': 'http://schemas.openxmlformats.org/drawingml/2006/picture'})
        pic = _sub(gdata, f'{{{PIC_NS}}}pic')
        nv = _sub(pic, f'{{{PIC_NS}}}nvPicPr')
        _sub(nv, f'{{{PIC_NS}}}cNvPr', {'id': str(self.docpr_id), 'name': os.path.basename(abs_path)})
        _sub(nv, f'{{{PIC_NS}}}cNvPicPr')
        bf = _sub(pic, f'{{{PIC_NS}}}blipFill')
        _sub(bf, f'{{{A_NS}}}blip', {f'{{{R_NS}}}embed': rid})
        st = _sub(bf, f'{{{A_NS}}}stretch')
        _sub(st, f'{{{A_NS}}}fillRect')
        sp = _sub(pic, f'{{{PIC_NS}}}spPr')
        xf = _sub(sp, f'{{{A_NS}}}xfrm')
        _sub(xf, f'{{{A_NS}}}off', {'x': '0', 'y': '0'})
        _sub(xf, f'{{{A_NS}}}ext', {'cx': str(cx), 'cy': str(cy)})
        pg = _sub(sp, f'{{{A_NS}}}prstGeom', {'prst': 'rect'})
        _sub(pg, f'{{{A_NS}}}avLst')

        p_cap = make_para(
            [(caption, {'sz': 17, 'italic': True, 'color': '334155'})],
            align='center', space_before=20, space_after=110, line=230,
        )
        return [p_img, p_cap]


def update_cover_page(root: ET.Element) -> None:
    """Update Ain Shams University Cover Page Template in-place (preserving logo & styles)."""
    tables = root.findall(f'.//{wtag("tbl")}')
    assert len(tables) >= 2, 'Expected 2 cover tables in Cover Page Template.docx'

    # Table 0: Official Header (Left dept, Center ASU logo, Right metadata)
    t0_cells = tables[0].findall(f'.//{wtag("tr")}')[0].findall(wtag('tc'))
    # Cell 0: update Department paragraph cleanly (Mechatronics Engineering Department)
    c0_ps = t0_cells[0].findall(wtag('p'))
    if len(c0_ps) >= 3:
        ts = c0_ps[2].findall(f'.//{wtag("t")}')
        if ts:
            ts[0].text = 'Mechatronics Engineering Department'
            for extra in ts[1:]:
                extra.text = ''
    # Cell 2: keep Course Code, Team, and Assignment only (remove Date and Section)
    meta_lines = [
        'Course Code: MCT443s',
        'Team: 10',
        'Assignment: Final Project Report',
    ]
    c2_ps = t0_cells[2].findall(wtag('p'))
    for pi, p in enumerate(c2_ps):
        if pi < len(meta_lines):
            ts = p.findall(f'.//{wtag("t")}')
            if ts:
                ts[0].text = meta_lines[pi]
                for extra in ts[1:]:
                    extra.text = ''
        else:
            t0_cells[2].remove(p)

    # Table 1: Student Roster Table — keep ONLY Name & ID columns (remove Note and Grade!)
    tbl_grid = tables[1].find(wtag('tblGrid'))
    if tbl_grid is not None:
        gcols = tbl_grid.findall(wtag('gridCol'))
        for extra_gc in gcols[2:]:
            tbl_grid.remove(extra_gc)
        if len(gcols) >= 2:
            gcols[0].set(wtag('w'), '6200')
            gcols[1].set(wtag('w'), '2728')

    t1_rows = tables[1].findall(wtag('tr'))
    # Remove trailing empty rows 9 and 10 first
    for extra_tr in t1_rows[9:]:
        tables[1].remove(extra_tr)
    t1_rows = tables[1].findall(wtag('tr'))

    col_widths = ('6200', '2728')
    for ri, tr in enumerate(t1_rows):
        tcs = tr.findall(wtag('tc'))
        for extra_tc in tcs[2:]:
            tr.remove(extra_tc)
        tcs = tr.findall(wtag('tc'))
        for ci, tc in enumerate(tcs[:2]):
            tc_pr = tc.find(wtag('tcPr'))
            if tc_pr is not None:
                tc_w = tc_pr.find(wtag('tcW'))
                if tc_w is not None:
                    tc_w.set(wtag('w'), col_widths[ci])
        if ri >= 1 and (ri - 1) < len(TEAM_10):
            name, sid = TEAM_10[ri - 1]
            for ci, txt in enumerate((name, sid)):
                ts = tcs[ci].findall(f'.//{wtag("t")}')
                if ts:
                    ts[0].text = txt
                    for extra in ts[1:]:
                        extra.text = ''
                else:
                    p = tcs[ci].find(wtag('p'))
                    if p is not None:
                        r = _sub(p, wtag('r'))
                        r.append(_rpr(size_half_pt=22, font='Calibri', color='000000'))
                        _sub(r, wtag('t'), {}, txt)

    # Insert crisp Report Title block right before Table 1 & Repo link right after Table 1
    body = root.find(wtag('body'))
    body_children = list(body)
    t1_idx = body_children.index(tables[1])

    title_p = make_para(
        [('MCT443s — Design of Autonomous Systems\n', {'sz': 32, 'bold': True, 'color': '0F3D75'}),
         ('Autonomous Mobile Robot (AMR) Technical Report', {'sz': 26, 'bold': True, 'color': '1E293B'})],
        align='center', space_before=140, space_after=60, line=280,
    )
    sub_p = make_para(
        [('4WD Skid-Steer Platform · ROS 2 Jazzy · Gazebo Harmonic · MATLAB/Simulink Bonus · Physical Hardware Validation',
          {'sz': 19, 'italic': True, 'color': '475569'})],
        align='center', space_before=20, space_after=180, line=240,
    )
    body.insert(t1_idx, sub_p)
    body.insert(t1_idx, title_p)

    # Add GitHub Repository Box below the student table (Section 9.2 requirement)
    t1_new_idx = list(body).index(tables[1])
    repo_p = make_para(
        [('GitHub Repository (Section 9.2): ', {'sz': 19, 'bold': True, 'color': '0F3D75'}),
         ('https://github.com/yousefedrees/MCT443s-AMR-Project\n', {'sz': 19, 'bold': True, 'color': '1D4ED8'}),
         ('(Kept private until submission deadline and published upon submission per project policy.)',
          {'sz': 17, 'italic': True, 'color': '475569'})],
        align='center', space_before=240, space_after=80, line=250, shading='F1F5F9',
    )
    body.insert(t1_new_idx + 1, repo_p)


def build_report_body(imgs: ImageRegistry) -> list[ET.Element]:
    els: list[ET.Element] = []

    # =========================================================================
    # EXECUTIVE SUMMARY
    # =========================================================================
    els.append(make_h1('Executive Summary', page_break=True))
    els.append(make_para(
        'This technical report documents the complete design, mathematical modeling, ROS 2 Jazzy software architecture, '
        'Gazebo Harmonic simulation, optional MATLAB/Simulink bonus modeling, and physical hardware validation of '
        'Team 10\'s Autonomous Mobile Robot (AMR) for MCT443s (Design of Autonomous Systems). The robot is a compact '
        '4WD skid-steer ground vehicle (38.5 × 29.5 × 24.15 cm, 3.553 kg) equipped with a calibrated OV5647 CSI camera, '
        'VL53L0X Time-of-Flight (ToF) rangefinder, MPU6050 6-DOF IMU, 4× GA25-370 quadrature wheel encoders, an ESP32 '
        'real-time motor controller, and an onboard Raspberry Pi 4 running the complete autonomy stack.',
        space_after=80,
    ))
    els.append(make_table(
        ['Platform', 'Task 1 Best [s]', 'Task 2 Best [s] (40 cm)', 'Combined Fast [s]', 'Collisions / Touches', 'Key Highlight'],
        [
            ['**Gazebo Harmonic (24 Runs)**', '**12.78**', '**13.64**', '**26.42**', '0 / 0', 'EKF cuts drift 6.3×; shifted-obs verified'],
            ['**MATLAB/Simulink (66 Runs)**', '**13.90**', '**15.14**', '**29.04**', '0 / 0', 'FOPDT + slip + Bode PM = 64.3°'],
            ['**Physical Hardware (10 m)**', '**13.80**', '**15.92**', '**29.72**', '0 / 0', 'Live auto-lane; e_y RMSE 0.61–1.95 cm'],
        ],
        [2050, 1200, 1450, 1250, 1250, 2160],
        font_sz=16, center_cols={1, 2, 3, 4},
    ))

    # =========================================================================
    # SECTION 1: ROBOT DESIGN
    # =========================================================================
    els.append(make_h1('1. Robot Design'))
    els.append(make_para(
        'The mechanical assembly (SolidWorks Assem2.SLDASM) uses a rigid three-tier laser-cut acrylic deck (base, middle, '
        'and top plates) enclosed by 3D-printed PLA side shells. All four wheels are independently driven by GA25-370 '
        '12 V DC gearmotors (250 RPM, 1:34 gear ratio, 1500 PPR output-shaft quadrature encoders) coupled via 30 mm brass '
        'hex couplers to 85 mm studded rubber wheels (84.0 mm loaded effective OD). The outer tire-to-tire width is '
        '29.5 cm, safely satisfying the ≤ 30.0 cm specification inside a 40.0 cm lane (±4.25 cm inner-tape clearance).',
    ))
    els.append(make_table(
        ['Subsystem / Parameter', 'Specification', 'Notes / Compliance'],
        [
            ['Overall Envelope (L × W × H)', '38.50 × 29.50 × 24.15 cm', '29.5 cm ≤ 30.0 cm width limit; 2.15 cm ground clearance'],
            ['Total Mass & Wheel Geometry', '3.553 kg; L = 18.0 cm, b = 25.7 cm', 'r_eff = 0.0420 m (URDF) / 0.04233 m (calibrated HW)'],
            ['Actuation & Motor Driver', '4× GA25-370 + Hiwonder SA8870C (I2C)', '4WD skid-steer; loaded top speed ~0.76 m/s; 300 ms WD'],
            ['Compute Architecture', 'Raspberry Pi 4 (4 GB) + ESP32 DevKit', '115200 baud UART; isolated 5 V/3 A Pi buck & 12 V drive'],
            ['Lane Perception Camera', 'OV5647 5 MP 130° CSI Camera', 'Indexed tilt mount at 30° pitch (z = 21.85 cm pivot)'],
            ['Obstacle & Inertial Sensors', 'VL53L0X ToF (0x29) + MPU6050 IMU (0x68)', 'ToF at x = +18.2 cm, z = 17.5 cm; IMU on middle deck'],
        ],
        [2400, 3200, 3760], font_sz=16,
    ))
    els.extend(imgs.add_figure(
        'docs/report/figures/fig_urdf_views.png', 6.45,
        'Figure 1: Validated 4WD CAD/URDF geometry showing isometric assembly, 38.5 × 29.5 cm footprint, 30° camera tilt tower, and front ToF holder.',
    ))

    # =========================================================================
    # SECTION 2: SYSTEM ARCHITECTURE
    # =========================================================================
    els.append(make_h1('2. System Architecture'))
    els.append(make_para(
        'The software follows a deterministic three-layer architecture decoupling low-level real-time hardware control '
        'from high-level ROS 2 Jazzy autonomy and remote laptop supervision. Both simulation (Gazebo Harmonic) and physical '
        'hardware share the exact same ROS 2 topic contract (/camera/image_raw, /tof/range, /wheel/odom_raw, /imu/data_raw, '
        '/odometry/filtered, /cmd_vel, /estop), enabling seamless sim-to-real deployment via core.launch.py.',
    ))
    els.append(make_bullet('Real-Time Firmware Layer (ESP32, 50 Hz):', 'Reads 4 quadrature encoders, MPU6050 IMU, and VL53L0X ToF; runs a 50 Hz gyro-lead yaw feedback loop + per-wheel PI speed control; enforces a 300 ms UART watchdog and hardware E-stop.'))
    els.append(make_bullet('Onboard Autonomy Layer (Raspberry Pi 4, ROS 2 Jazzy):', 'Executes camera_node, lane_node, tof_calib_node, obstacle_node, encoder_filter_node, ekf_filter_node, and control_node strictly under ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST during races to eliminate Wi-Fi DDS latency.'))
    els.append(make_bullet('Operator & Digital-Twin Layer (Laptop):', 'Provides three remote SSH tools—Hardware Calibration Studio (hw_gui), Competition Race Dashboard (run_gui), and a 3D WebGL Digital Twin GUI (doomsday_gui)—supporting live telemetry, camera checks, manual drive, Spacebar E-STOP, and CSV logging.'))
    els.extend(imgs.add_figure(
        'docs/report/figures/fig_system_architecture.png', 6.50,
        'Figure 2: End-to-end hardware, ROS 2 Jazzy LOCALHOST autonomy stack, and remote operator topic dataflow.',
    ))

    # =========================================================================
    # SECTION 3: MATHEMATICAL MODELING
    # =========================================================================
    els.append(make_h1('3. Mathematical Modeling'))
    els.append(make_para(
        'In the ROS REP-103 planar frame (+X forward, +Y left, +Z up), the 4WD skid-steer vehicle is modeled by equivalent '
        'differential-drive kinematics using an empirically calibrated effective track width b_eff that captures lateral '
        'tire scrub during yaw rotation:',
    ))
    els.append(make_equation('v = (v_R + v_L) / 2,    ω = (v_R − v_L) / b_eff,    v_L = v − (b_eff/2)·ω,    v_R = v + (b_eff/2)·ω', '(1)'))
    els.append(make_equation('ẋ = v·cos(ψ),    ẏ = v·sin(ψ),    ψ̇ = ω', '(2)'))
    els.append(make_para(
        'Physical calibration via 2.0 m / 8.15 m straight drives and rolling-arc comparisons against the calibrated IMU '
        'yielded r_L = 0.042322 m, r_R = 0.042342 m (diameter ratio E_d = 1.00047), and b_eff = 0.4289 m compared to nominal '
        'b = 0.2570 m (scrub factor E_b = b_eff / b = 1.6688). Longitudinal and angular actuator dynamics were identified '
        'from hardware step-response CSVs (bench_step_015/035/050) as a First-Order Plus Dead-Time (FOPDT) plant:',
    ))
    els.append(make_equation('G_v(s) = e^(−L_v·s) / (τ_v·s + 1),   L_v = 0.120 s, τ_v = 0.100 s  (τ_eff = 0.220 s);   τ_w = 0.200–0.290 s', '(3)'))
    els.append(make_para(
        'Relative to a straight lane centerline y_ref, the cross-track lateral error e_y = y_ref − y and heading error '
        'e_psi = ψ_ref − ψ obey linearized double-integrator dynamics (ė_y ≈ v_0·e_psi, ė_psi = −ω), giving open-loop '
        'transfer function e_y(s)/ω(s) = −v_0 / s². Obstacle clearance is evaluated using exact 2D Oriented Bounding Box '
        '(OBB) Separating Axis Theorem distance between the 0.385 × 0.295 m chassis and each obstacle box.',
    ))

    # =========================================================================
    # SECTION 4: SIMULATION METHODOLOGY
    # =========================================================================
    els.append(make_h1('4. Simulation Methodology (Gazebo & MATLAB/Simulink)'))
    els.append(make_h2('4.1 ROS 2 Jazzy & Gazebo Harmonic Digital Twin'))
    els.append(make_para(
        'The full URDF/Xacro model (exact CAD masses, inertias, and collision primitives) runs in Gazebo Harmonic '
        '(gz-sim 8, 1 ms physics step) with DiffDrive actuation, 30 Hz camera_ros image bridge, 50 Hz IMU, and a 16° cone '
        'ToF ray sensor. Four standardized SDF worlds were built and validated automatically via scripts/run_gazebo_validation.py:',
    ))
    els.append(make_bullet('Task 1 World (task1_lane.sdf):', '10 m single-lane black-tape corridor (0.40 m width) tested at nominal spawn and disturbed spawn (+3 cm lateral, −5° yaw).'))
    els.append(make_bullet('Task 2 Standard & Hardware-Equivalent Worlds:', 'task2_obstacles.sdf (22 cm cubes at 4 m R / 8 m L) and task2_obstacles_40cm.sdf (40 cm full-lane boxes matching physical tests).'))
    els.append(make_bullet('Task 2 Shifted-Obstacle World (task2_obstacles_shifted.sdf):', 'Obstacles moved to 3.2 m R and 7.1 m L to verify purely sensor-triggered avoidance without hardcoded positions.'))
    els.append(make_para(
        'Separate simulation YAML profiles (sim_safe_mode.yaml, sim_fast_mode.yaml) synchronize speeds (0.55/0.36 and '
        '0.80/0.65 m/s) to hardware while accounting for Gazebo\'s nominal b = 0.257 m DiffDrive vs. ESP32\'s b_eff = 0.4289 m.',
    ))

    els.append(make_h2('4.2 MATLAB / Simulink Bonus Implementation (Section 5.7)'))
    els.append(make_para(
        'As an optional bonus, two standalone Simulink models—task1_lane_follow.slx (33 runs) and task2_avoidance.slx '
        '(33 runs)—were implemented in MATLAB R2024b (base MATLAB + Simulink only, ode4 at 300 Hz) mirroring the exact '
        'ROS 2 bus contracts, 9-ray virtual ToF cone, 9-state supervisory FSM, FOPDT actuator lag, ±6 cm switch skid-slip, '
        'battery voltage sag (0.68 m/s), and linearized Bode stability analysis. All Simulink models run offline in base '
        'MATLAB + Simulink and export tuned candidate parameter profiles (safe_tuned / fast_tuned) alongside the validated '
        'ROS 2 hardware configurations.',
    ))

    # =========================================================================
    # SECTION 5: PERCEPTION ALGORITHMS
    # =========================================================================
    els.append(make_h1('5. Perception Algorithms'))
    els.append(make_h2('5.1 Camera-Based Lane Detection & Automatic Lane Identification'))
    els.append(make_para(
        'The OV5647 camera (320 × 240 @ 30 Hz, calibrated over 122 checkerboard frames using plumb_bob distortion) is '
        'undistorted and warped into a metric Bird\'s-Eye-View (BEV) ground plane via Inverse Perspective Mapping (IPM) '
        'using the mechanical 30° downward pitch. Black electrical tape is segmented using combined adaptive luminance '
        'thresholding, max gray cap, and chroma suppression to reject floor glare and colored shadows. A multi-row '
        'sliding-window / histogram tracker extracts lane boundaries, computes lateral error e_y, heading error e_psi, '
        'and a normalized confidence score [0, 1] published on /perception/lane_state.',
    ))
    els.append(make_para(
        'In Task 2 (active_lane = 0 Auto-Detect mode), lane_node inspects the 3-tape geometry across the 0.80 m dual-lane '
        'BEV window to automatically classify whether the robot starts in the Right (+1) or Left (−1) lane within ~0.6 s '
        'before motion begins, eliminating manual lane selection errors.',
    ))
    els.extend(imgs.add_figure(
        'docs/report/figures/fig_bev_composite.png', 6.45,
        'Figure 3: Live OpenCV Bird\'s-Eye-View (BEV) perception overlays during Task 1 tracking, Task 2 dual-lane following, and mid-switch transition.',
    ))

    els.append(make_h2('5.2 VL53L0X ToF Calibration & Obstacle Filtering'))
    els.append(make_para(
        'Host-side multi-point calibration of the VL53L0X infrared ToF sensor over 9 reference distances (0.05–1.20 m, '
        '900 samples) identified a +26.64 mm raw bias and selected a robust offset_only model (−26.64 mm), cutting '
        'distance RMSE by 47.9% (34.8 mm → 18.1 mm validation / 22.4 mm training). Because the VL53L0X has a fixed ~25° '
        'cone (non-programmable ROI), obstacle_node applies a 5-sample median filter, finite-range gating, and '
        'hysteresis thresholds (detect = 0.90–1.08 m, clear = 1.00–1.28 m) with consecutive-sample confirmation to reject '
        'transient IR spikes while preventing adjacent-lane false triggers.',
    ))

    # =========================================================================
    # SECTION 6: STATE ESTIMATION
    # =========================================================================
    els.append(make_h1('6. State Estimation (2D Extended Kalman Filter)'))
    els.append(make_para(
        'Skid-steer 4WD vehicles suffer severe heading error from raw wheel odometry during turns because lateral tire '
        'scrub violates ideal rolling kinematics. We deploy robot_localization\'s ekf_filter_node at 50 Hz in 2D planar mode '
        'with a clean, non-redundant fusion architecture:',
    ))
    els.append(make_bullet('Wheel Odometry (odom0 = /wheel/odom_raw @ 50 Hz):', 'Pre-filtered by encoder_filter_node (I2C spike rejection, 3-sample median, EMA α = 0.65, calibrated r_eff and b_eff). Fuses ONLY longitudinal velocity v_x and the planar zero-lateral-velocity constraint v_y = 0 (raw encoder pose and wheel yaw rate are intentionally excluded).'))
    els.append(make_bullet('IMU Gyroscope (imu0 = /imu/data_raw @ 50 Hz):', 'MPU6050 Z-axis angular velocity ω_z calibrated for stationary bias and scale (gyro_z_scale = 1.00076, variance 2.885 × 10⁻⁷ rad²/s²).'))
    els.append(make_para(
        'Against Gazebo ground truth in Task 2 Fast, raw wheel odometry drifted to 90.0–90.6 mm position RMSE and '
        '3.53–3.55° yaw RMSE, while the EKF maintained 14.2–14.9 mm position RMSE (6.3× improvement) and 0.13° yaw RMSE '
        '(27× improvement). On physical Task 2 hardware, EKF prevented 28.1 cm of raw wheel-odometry drift over 10.2 m.',
    ))
    els.extend(imgs.add_figure(
        'docs/simulation/figures/fig4_ekf_vs_raw_odom.png', 6.30,
        'Figure 4: Gazebo ground-truth localization comparison showing EKF (wheel v_x + IMU ω_z) eliminating 4WD skid-steer raw odometry yaw and position drift.',
    ))

    # =========================================================================
    # SECTION 7: CONTROL DESIGN & STABILITY ANALYSIS
    # =========================================================================
    els.append(make_h1('7. Control Design & Stability Analysis'))
    els.append(make_h2('7.1 Stanley-Inspired Lane Follower with 50 Hz Gyro-Lead Damping'))
    els.append(make_para(
        'During LANE_FOLLOW, control_node (50 Hz) computes the yaw-rate command using a Stanley-inspired nonlinear law '
        'augmented by clean EKF yaw-rate damping, coupled with error-based forward speed scaling:',
    ))
    els.append(make_equation('ω_cmd = k_ψ·e_psi + k_w·atan2(k_e·e_y, max(v_est, 0) + k_soft) − k_d,yaw·ω_est', '(4)'))
    els.append(make_equation('v_cmd = max(v_min, v_cruise / (1 + α_y·|e_y| + α_ψ·|e_psi|))', '(5)'))
    els.append(make_para(
        'In MATLAB/Simulink linearized analysis (T_cam = 40 ms, T_imu = 20 ms, τ_w = 0.20 s), Stanley + k_d,yaw '
        'outperformed classical lateral PD/PID controllers by a wide margin: because the plant e_y/ω = v_0/s² is already '
        'Type 2, adding integral gain K_i > 0 introduces triple-integrator phase lag, while differentiating noisy 30 Hz '
        'camera e_y degrades margins to GM = 8.3 dB / PM = 29.1° (settling 9.68 s). By contrast, Stanley + k_d,yaw '
        'achieves GM = 33.4 dB, PM = 59.8° (64.3° with proposed k_soft = 0.40), settling in 2.14–3.10 s with half the peak steering effort.',
    ))
    els.extend(imgs.add_figure(
        'matlab_simulink/matlab_simulink_bonus/figures/fig2_task1_pid_vs_stanley.png', 6.20,
        'Figure 5: MATLAB/Simulink Task 1 disturbance-recovery comparison (+3 cm, −5°): Stanley + k_d,yaw vs. classical PD, PID, and PD+Heading.',
    ))

    els.append(make_h2('7.2 Skewed-Cosine Lane Switching & 9-State Supervisory FSM'))
    els.append(make_para(
        'For Task 2 obstacle avoidance, control_node operates a deterministic 9-state Finite State Machine: '
        'WAIT_SENSORS → LANE_FOLLOW → SWITCH_INITIATE → SWITCH_TRANSITION → LANE_SETTLE → LANE_FOLLOW → FINISH_COAST → '
        'FINISHED, guarded by SAFE_STOP (sensor/timeout/covariance fault) and latched EMERGENCY_STOP (obstacle / /estop). '
        'Upon confirmed ToF detection, the robot tracks a skewed-cosine lateral S-curve y_ref(u) across Δy = ±0.40 m '
        '(exponent p = 1.35–1.40 for rapid early obstacle clearance and flat exit alignment), blending smoothly from EKF '
        'odometry to target-lane camera feedback past u ≥ 0.50 (canceling ~6 cm 4WD lateral skid-slip). On the ESP32, '
        'an inner 50 Hz gyro-lead yaw loop cuts turn-in lag from ~350–540 ms to ~140–240 ms.',
    ))
    els.append(make_table(
        ['Parameter', 'Safe Mode (HW / Sim)', 'Fast Mode (HW)', 'Fast Mode (Gazebo Sim)', 'Simulink Proposed (fast_tuned)'],
        [
            ['v_cruise / v_switch [m/s]', '0.55 / 0.36', '0.80 / 0.65', '0.80 / 0.65', '0.74 / 0.58'],
            ['k_ψ / k_e / k_d,yaw', '1.9 / 1.2 / 0.42', '2.5 / 2.4 / 0.38', '2.5 / 2.4 / 0.38', '2.5 / 2.4 / 0.38'],
            ['k_soft [m/s]', '0.15 / 0.20', '0.15', '0.20', '0.40 (PM +4.5°)'],
            ['switch_length_m / skew', '1.55 m / 1.40', '1.18 m / 1.35', '1.18 m / 1.35', '1.18 m / 1.35'],
            ['switch_ff_scale / k_ψ,sw', '0.95 / 1.9 (Sim 1.18/3.4)', '1.02 / 2.2', '1.22 / 5.2', '1.02 / 2.2 (k_e,sw = 3.0)'],
            ['hard_estop_dist_m (T2)', '0.25 m', '0.00 m (disabled)', '0.18 m (0 false trips)', '0.18 m (0 false trips)'],
        ],
        [2300, 1850, 1650, 1750, 1810], font_sz=15, center_cols={1, 2, 3, 4},
    ))
    els.extend(imgs.add_figure(
        'matlab_simulink/matlab_simulink_bonus/figures/fig_stability_analysis.png', 6.20,
        'Figure 6: Linearized Bode stability margins (GM, PM, delay margin) across Safe, Fast, Simulink-tuned, Gazebo, and classical PD/PID controllers.',
    ))

    # =========================================================================
    # SECTION 8: ROS 2 IMPLEMENTATION
    # =========================================================================
    els.append(make_h1('8. ROS 2 Implementation'))
    els.append(make_para(
        'The ROS 2 Jazzy workspace (ros2_ws/) is organized into three modular packages: amr_interfaces (custom '
        'LaneState.msg and ObstacleState.msg), amr_robot (all perception, calibration, hardware bridge, control, '
        'goto_pose_node, URDF/Xacro, and GUI nodes), and amr_sim (Gazebo Harmonic worlds, bridges, and simulation configs). '
        'All 43 automated pytest regression tests pass cleanly across lane vision, obstacle filtering, EKF contracts, '
        'control FSM safety transitions, ToF/encoder calibration, and simulation asset integrity.',
    ))
    els.append(make_table(
        ['ROS 2 Node', 'Subscribed Topics', 'Published Topics', 'Rate'],
        [
            ['esp32_bridge_node', '/cmd_vel, /estop', '/wheel/odom_unfiltered, /imu/data_raw, /tof/range_raw', '50 Hz'],
            ['encoder_filter_node', '/wheel/odom_unfiltered', '/wheel/odom_raw (calibrated & slip-cov)', '50 Hz'],
            ['tof_calib_node', '/tof/range_raw', '/tof/range (offset −26.64 mm)', '25–50 Hz'],
            ['lane_node', '/camera/image_raw, /task/active_lane', '/perception/lane_state, /perception/detected_lane', '30 Hz'],
            ['obstacle_node', '/tof/range', '/perception/obstacle_state (median + hysteresis)', '25 Hz'],
            ['ekf_filter_node', '/wheel/odom_raw, /imu/data_raw', '/odometry/filtered + odom→base_footprint TF', '50 Hz'],
            ['control_node', '/odometry/filtered, /perception/*, /estop', '/cmd_vel, /task/active_lane, /control/state', '50 Hz'],
        ],
        [1950, 2950, 3560, 900], font_sz=15, center_cols={3},
    ))

    # =========================================================================
    # SECTION 9: EXPERIMENTAL RESULTS
    # =========================================================================
    els.append(make_h1('9. Experimental Results'))
    els.append(make_h2('9.1 Gazebo Harmonic 24-Run Validation Suite'))
    els.append(make_para(
        'Following Section 7.3 (three consecutive runs per task), 24 reproducible Gazebo Harmonic trials were executed '
        'covering Safe (0.55/0.36 m/s) and Fast (0.80/0.65 m/s) modes, 22 cm and 40 cm full-lane obstacles, disturbed '
        'Task 1 starts (+3 cm, −5°), and shifted Task 2 obstacles (3.2 m / 7.1 m). All 20 simulation-profile trials '
        'completed with 0 collisions and 0 outer-tape touches. Fast-mode best times reached 12.78 s (Task 1) and '
        '13.64 s (Task 2, both 22 cm and 40 cm obstacles) for a combined best time of 26.42 s, with 2.33–2.66 cm exact '
        'geometric OBB clearance on 40 cm full-lane boxes and 0.0–0.6 mm switch overshoot.',
    ))
    els.extend(imgs.add_figure(
        'docs/simulation/figures/fig2_task2_trajectory.png', 6.20,
        'Figure 7: Gazebo Harmonic Task 2 2D ground-truth trajectories across 22 cm, 40 cm hardware-equivalent, and shifted (3.2 m / 7.1 m) obstacle worlds.',
    ))
    els.extend(imgs.add_figure(
        'docs/simulation/figures/fig3_task2_control_and_fsm.png', 6.20,
        'Figure 8: Gazebo Task 2 Fast control commands (v_cmd, ω_cmd), lateral/heading errors, ToF range profile, and 9-state FSM transitions.',
    ))

    els.append(make_h2('9.2 MATLAB / Simulink Bonus Validation (66 Runs)'))
    els.append(make_para(
        'Across 33 Task 1 and 33 Task 2 automated scenarios, the Simulink plant reproduced real hardware dynamics '
        '(FOPDT lag, ±6 cm switch slip, battery sag). Under the repo Fast YAML with FOPDT lag or +6 cm slip on 40 cm '
        'boxes, Simulink exposed a tight-corner grazing risk (0.22 cm nominal clearance); applying the proposed '
        'fast_tuned refinements (k_soft = 0.40, k_e_switch = 3.0, switch_blend_start_u = 0.40, hard_estop_dist_m = 0.18 m) '
        'restored 0 collisions and 0 tape touches across every stress scenario (Task 1 Fast 13.90 s, Task 2 Fast-Tuned '
        '15.14 s, combined 29.04 s) while correctly triggering EMERGENCY_STOP on blocked-target-lane faults.',
    ))
    els.extend(imgs.add_figure(
        'matlab_simulink/matlab_simulink_bonus/figures/fig4_task2_trajectories.png', 6.20,
        'Figure 9: MATLAB/Simulink Task 2 trajectories verifying zero collisions across 22 cm, 40 cm, ±6 cm slip, FOPDT, and shifted obstacle scenarios.',
    ))

    els.append(make_h2('9.3 Physical Hardware 10 m Track Results (Fast Mode)'))
    els.append(make_para(
        'Live physical track trials were conducted on the assembled 4WD robot (amr@192.168.12.23, Zero-Wi-Fi-DDS '
        'LOCALHOST execution, black electrical tape 40 cm lanes, 40 cm cardboard obstacles at 4 m and 8 m, auto-lane '
        'detection enabled). Both tasks completed the full 10 m course autonomously at Fast mode (0.80 / 0.65 m/s) with '
        'a combined time of 29.716 s:',
    ))
    els.append(make_bullet('Task 1 Fast (t1_fast_run1):', 'FINISHED in 13.796 s over 10.033 m EKF distance; lateral RMSE = 1.95 cm (max 6.07 cm), heading RMSE = 1.88°, peak v = 0.87 m/s, zero manual intervention.'))
    els.append(make_bullet('Task 2 Fast (t2_fast_run1):', 'FINISHED in 15.920 s over 10.236 m; auto-detected starting lane in 0.63 s; executed 2 clean autonomous switches (Sw 1 = 2.20 s, min ToF 0.566 m; Sw 2 = 2.05 s, min ToF 0.397 m); LANE_FOLLOW lateral RMSE = 0.61 cm (max 3.36 cm), heading RMSE = 0.81°.'))
    els.extend(imgs.add_figure(
        'docs/report/figures/fig_hardware_runs.png', 6.45,
        'Figure 10: Physical hardware 10 m Fast-mode telemetry plots for Task 1 (13.80 s) and Task 2 (15.92 s, two 40 cm obstacles at 4 m and 8 m).',
    ))

    # =========================================================================
    # SECTION 10: CROSS-PLATFORM PERFORMANCE ANALYSIS
    # =========================================================================
    els.append(make_h1('10. Performance Analysis: Gazebo vs. Hardware vs. MATLAB'))
    els.append(make_para(
        'Comparing all three platforms side-by-side demonstrates strong quantitative consistency in completion time, '
        'switch timing, and tracking precision while clearly isolating physical sim-to-real effects:',
    ))
    els.append(make_table(
        ['Metric (10 m Course, 40 cm Obs)', 'Gazebo Harmonic (Final Sim)', 'MATLAB / Simulink (HW Plant)', 'Physical Hardware (Live 10 m)'],
        [
            ['Task 1 Safe / Fast Best [s]', '18.38 / **12.78**', '18.64 / **13.90**', '— / **13.80**'],
            ['Task 2 Safe / Fast Best [s]', '21.44 / **13.64**', '22.34 / **15.14**', '— / **15.92**'],
            ['Combined Best Fast Time [s]', '**26.42**', '**29.04**', '**29.72** (+12.5% vs. Gz, +2.3% vs. ML)'],
            ['Task 1 Fast Lat RMSE [mm]', '2.44 mm (0.04°)', '0.49 mm (5.75 mm dist.)', '19.5 mm (1.88°)'],
            ['Task 2 Fast LF Lat RMSE [mm]', '2.91 mm (0.23°)', '2.48 mm (fast_tuned)', '**6.1 mm** (0.81°)'],
            ['Task 2 Fast Sw 1 / Sw 2 Dur [s]', '2.02 / 2.02 s', '2.05 / 2.05 s', '2.20 / 2.05 s'],
            ['Min Clearance / ToF Range', '2.33 cm OBB / 0.585 m ToF', '2.21 cm OBB (FOPDT)', '0.397 m measured ToF (0 hits)'],
            ['EKF vs. Raw Odom Error', '14.5 vs. 90.1 mm (6.3×)', 'Ideal / ±6 cm slip test', '28.1 cm raw drift corrected'],
            ['Collisions / Outer Tape Touches', '0 / 0 (20/20 sim runs)', '0 / 0 (tuned suite)', '0 / 0 (10 m Fast runs)'],
        ],
        [2460, 2250, 2300, 2350], font_sz=15, center_cols={1, 2, 3},
    ))
    els.extend(imgs.add_figure(
        'docs/report/figures/fig_cross_platform_comparison.png', 6.50,
        'Figure 11: Unified cross-platform comparison of 10 m completion time, lateral tracking RMSE vs. 42.5 mm tape margin, and EKF localization accuracy.',
    ))
    els.append(make_bullet('Why Hardware & MATLAB Are ~2.6–3.3 s Slower Than Gazebo in Combined Fast:', 'Gazebo DiffDrive responds with ~40–60 ms lag and hits 0.80 m/s effortlessly, whereas physical GA25-370 motors under 3.553 kg load experience FOPDT lag (L + τ = 0.22 s), tire-scrub yaw resistance (b_eff = 0.4289 m), and realistic camera-noise speed scaling. Notably, MATLAB\'s FOPDT hardware plant (29.04 s) predicted physical hardware (29.72 s) within 2.3%!'))
    els.append(make_bullet('Why Separate Simulation vs. Hardware Profiles Are Essential:', 'Running raw hardware YAMLs directly in Gazebo clipped Obstacle 1 in 40 cm trials because hardware gains assume ESP32\'s internal b_eff = 0.4289 m scaling and 1.08 m VL53L0X trigger, whereas Gazebo uses nominal b = 0.257 m and 1.00 m trigger. Maintaining dedicated sim_*_mode.yaml and hardware YAMLs ensures honest fidelity on both platforms.'))
    els.append(make_bullet('Geometric Clearance vs. Measured ToF Range:', 'Measured ToF range during physical turn-in (0.397–0.566 m) reflects forward beam distance before the corner clears; exact 2D OBB side clearance against 40 cm boxes is 2.2–3.7 cm (verified in Gazebo and Simulink), confirming the critical value of sub-centimeter LANE_FOLLOW accuracy (0.61 cm hardware RMSE).'))

    # =========================================================================
    # SECTION 11: DISCUSSION & CONCLUSIONS
    # =========================================================================
    els.append(make_h1('11. Discussion and Conclusions'))
    els.append(make_para(
        'Team 10 successfully designed, simulated, calibrated, and physically deployed a complete ROS 2 Jazzy autonomous '
        'ground vehicle satisfying all perception, localization, control, obstacle-avoidance, and bonus MATLAB/Simulink '
        'objectives of MCT443s. Key engineering conclusions and remaining competition actions include:',
    ))
    els.append(make_bullet('Key Achievements:', 'Achieved 100% pass rate across 20 finalized Gazebo simulation trials (26.42 s combined Fast), 66 offline MATLAB/Simulink runs with verified stability margins (PM = 59.8°–64.3°), 43/43 passing pytest regression tests, and live 10 m autonomous physical execution in 29.72 s combined Fast (13.80 s Task 1, 15.92 s Task 2 with auto-lane detection).'))
    els.append(make_bullet('Known Hardware Limitations & Mitigations:', '(1) VL53L0X fixed 25° cone cannot be narrowed in software—mitigated via −26.64 mm calibration, 5-sample median filtering, and hysteresis; (2) 4WD skid-steer tire scrub—mitigated via calibrated b_eff = 0.4289 m, ESP32 50 Hz gyro-lead loop, and wheel-v_x + IMU-ω_z EKF; (3) Wi-Fi DDS backpressure—eliminated by running Pi ROS 2 in LOCALHOST mode with SSH telemetry.'))
    els.append(make_bullet('Future Enhancements:', 'Further hardware trials can evaluate Simulink\'s proposed k_soft = 0.40 and Task 2 hard_estop_dist_m = 0.18 m tuning across additional consecutive runs to push competition margins even tighter.'))

    # =========================================================================
    # APPENDIX A: TEAM RESPONSIBILITY SHEET (SECTION 9.4)
    # =========================================================================
    els.append(make_h1('Appendix A: Team 10 Responsibility Sheet (Section 9.4)', page_break=True))
    els.append(make_para(
        'In accordance with Section 2 and Section 9.4 of the official MCT443s Project Specification, the table below '
        'documents each Team 10 member\'s responsibilities, subsystem ownership, and implementation contributions.',
    ))
    resp_rows = [
        ['Youssef Ismail\nZeina Hesham', '**Task 1 Control**',
         'Worked on lane following, heading and speed control. Tested and tuned the controller on the physical robot.'],
        ['Zeina Hesham\nHana Ramy', '**Task 2 Control**',
         'Worked on obstacle detection, lane-switching logic and the S-curve path. Tested and tuned obstacle avoidance on hardware.'],
        ['Catherine Safwat\nMina Abdelnour\nFarah Amr', '**MATLAB/Simulink – Task 1**',
         'Built the Task 1 Simulink model and compared and tuned lane-following controllers.'],
        ['Mina Abdelnour\nFarah Amr\nCatherine Safwat', '**MATLAB/Simulink – Task 2**',
         'Built the Task 2 Simulink model and evaluated lane switching and obstacle avoidance.'],
        ['Yousef Mohamed', '**Camera and Lane Detection**',
         'Worked on camera calibration, image processing, bird\'s-eye view and lane detection. Adjusted settings for track lighting.'],
        ['Omar Ayman\nYoussef Ismail', '**Localization and EKF**',
         'Worked on IMU and encoder calibration, sensor fusion and EKF tuning. Checked odometry on the physical robot.'],
        ['Yousef Mohamed\nHana Ramy', '**ROS 2 and Gazebo**',
         'Set up ROS 2 packages, topics and launch files. Worked on the URDF, Gazebo worlds, simulation tests, RViz, and GUI dashboard.'],
        ['Catherine Safwat\nMina Abdelnour\nFarah Amr', '**Hardware and Firmware**',
         'Worked on robot assembly, wiring, ESP32, motor testing and tuning, and ToF sensor calibration.'],
    ]
    els.append(make_table(
        ['Members', 'Responsibility', 'Work and Contributions'],
        resp_rows,
        [2150, 2250, 4960], font_sz=17, center_cols=set(),
    ))
    return els


def main() -> None:
    os.makedirs(OUT_DIR, exist_ok=True)
    imgs = ImageRegistry(start_rid=20, start_img=1)

    with zipfile.ZipFile(TEMPLATE_DOCX, 'r') as zin:
        doc_xml = zin.read('word/document.xml')
        rels_xml = zin.read('word/_rels/document.xml.rels')
        ct_xml = zin.read('[Content_Types].xml')

        # Preserve EVERY original namespace prefix from Cover Page Template.docx so mc:Ignorable stays 100% valid!
        for _, (pfx, uri) in ET.iterparse(io.BytesIO(doc_xml), events=('start-ns',)):
            ET.register_namespace(pfx, uri)

        doc_root = ET.fromstring(doc_xml)
        update_cover_page(doc_root)

        body = doc_root.find(wtag('body'))
        sect_pr = body.find(wtag('sectPr'))
        # Set crisp margins on all sides for sleek academic density while keeping cover clean
        if sect_pr is not None:
            pg_mar = sect_pr.find(wtag('pgMar'))
            if pg_mar is not None:
                pg_mar.set(wtag('top'), '900')
                pg_mar.set(wtag('bottom'), '900')
                pg_mar.set(wtag('left'), '1000')
                pg_mar.set(wtag('right'), '1000')
            body.remove(sect_pr)

        for el in build_report_body(imgs):
            body.append(el)

        if sect_pr is not None:
            body.append(sect_pr)

        # Serialize document.xml while its exact namespace table is registered
        doc_bytes = ET.tostring(doc_root, encoding='utf-8', xml_declaration=True)

        # Register new image relationships (using default namespace '' for .rels)
        ET.register_namespace('', REL_NS)
        rels_root = ET.fromstring(rels_xml)
        for rid, arch_path, _ in imgs.items:
            rel_target = arch_path.replace('word/', '', 1)
            ET.SubElement(rels_root, f'{{{REL_NS}}}Relationship', {
                'Id': rid,
                'Type': 'http://schemas.openxmlformats.org/officeDocument/2006/relationships/image',
                'Target': rel_target,
            })
        rels_bytes = ET.tostring(rels_root, encoding='utf-8', xml_declaration=True)

        # Ensure jpg & png content types exist (using default namespace '' for [Content_Types].xml)
        ET.register_namespace('', CT_NS)
        ct_root = ET.fromstring(ct_xml)
        existing_exts = {e.attrib.get('Extension', '').lower() for e in ct_root.findall(f'{{{CT_NS}}}Default')}
        for ext, ctype in (('png', 'image/png'), ('jpg', 'image/jpeg'), ('jpeg', 'image/jpeg')):
            if ext not in existing_exts:
                ET.SubElement(ct_root, f'{{{CT_NS}}}Default', {'Extension': ext, 'ContentType': ctype})
        ct_bytes = ET.tostring(ct_root, encoding='utf-8', xml_declaration=True)

        with zipfile.ZipFile(OUT_DOCX, 'w', zipfile.ZIP_DEFLATED) as zout:
            for item in zin.infolist():
                if item.filename == 'word/document.xml':
                    zout.writestr(item, doc_bytes)
                elif item.filename == 'word/_rels/document.xml.rels':
                    zout.writestr(item, rels_bytes)
                elif item.filename == '[Content_Types].xml':
                    zout.writestr(item, ct_bytes)
                else:
                    zout.writestr(item, zin.read(item.filename))
            for _, arch_path, disk_path in imgs.items:
                zout.write(disk_path, arch_path)

    print(f'Built DOCX: {OUT_DOCX}')

    # Convert to PDF via LibreOffice using an isolated profile
    r = subprocess.run(
        ['libreoffice', '-env:UserInstallation=file:///tmp/lo_report_prof',
         '--headless', '--convert-to', 'pdf', '--outdir', OUT_DIR, OUT_DOCX],
        capture_output=True, text=True, check=True,
    )
    pdf_path = os.path.splitext(OUT_DOCX)[0] + '.pdf'
    assert os.path.isfile(pdf_path), f'PDF conversion failed: {r.stdout}\n{r.stderr}'
    print(f'Built PDF : {pdf_path}')


if __name__ == '__main__':
    main()
