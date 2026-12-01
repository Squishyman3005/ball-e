# Fusion 360 script: dumps the active design into models/review/ so it can be checked outside Fusion.
# Run via Utilities > Scripts and Add-Ins > Scripts > "+" (point at this folder) > Run.
# Writes: report.json (components, sizes, parameters, interferences, clearances) + one STL per component.
import adsk.core, adsk.fusion, traceback, json, os, itertools

OUT_DIRS = [
    r'\\wsl.localhost\archlinux\home\sebas\ball-e\models\review',
    os.path.join(os.path.expanduser('~'), 'Desktop', 'fusion_review'),  # fallback if WSL path isn't reachable
]
CM_TO_MM = 10.0


def bbox_mm(b):
    mn, mx = b.minPoint, b.maxPoint
    return {'min': [round(v * CM_TO_MM, 2) for v in (mn.x, mn.y, mn.z)],
            'max': [round(v * CM_TO_MM, 2) for v in (mx.x, mx.y, mx.z)],
            'size': [round((b2 - b1) * CM_TO_MM, 2) for b1, b2 in ((mn.x, mx.x), (mn.y, mx.y), (mn.z, mx.z))]}


def pick_out_dir():
    for d in OUT_DIRS:
        try:
            os.makedirs(d, exist_ok=True)
            test = os.path.join(d, '.write_test')
            open(test, 'w').close(); os.remove(test)
            return d
        except Exception:
            continue
    raise RuntimeError('No writable output folder')


def run(context):
    ui = None
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface
        design = adsk.fusion.Design.cast(app.activeProduct)
        if not design:
            ui.messageBox('Open the assembly design first.'); return
        out = pick_out_dir()
        root = design.rootComponent
        report = {'design': app.activeDocument.name, 'units': 'mm', 'parameters': [], 'occurrences': [],
                  'root_bodies': [], 'interferences': [], 'min_distances': []}

        for p in design.userParameters:
            report['parameters'].append({'name': p.name, 'expression': p.expression, 'comment': p.comment})

        solids = []  # (label, BRepBody) for distance / interference checks
        for occ in root.allOccurrences:
            entry = {'path': occ.fullPathName, 'component': occ.component.name,
                     'linked': occ.isReferencedComponent, 'grounded': occ.isGrounded,
                     'visible': occ.isLightBulbOn, 'bbox': bbox_mm(occ.boundingBox), 'bodies': []}
            for b in occ.bRepBodies:
                if not b.isSolid:
                    continue
                pp = b.physicalProperties
                entry['bodies'].append({'name': b.name, 'volume_mm3': round(pp.volume * 1000, 1),
                                        'bbox': bbox_mm(b.boundingBox)})
                solids.append((f'{occ.fullPathName}/{b.name}', b))
            report['occurrences'].append(entry)

        for b in root.bRepBodies:
            if b.isSolid:
                report['root_bodies'].append({'name': b.name, 'bbox': bbox_mm(b.boundingBox)})
                solids.append((f'root/{b.name}', b))

        # Interference between every pair of solids
        if len(solids) > 1:
            coll = adsk.core.ObjectCollection.create()
            for _, b in solids:
                coll.add(b)
            ii = design.createInterferenceInput(coll)
            ii.areCoincidentFacesIncluded = False
            res = design.analyzeInterference(ii)
            for r in res:
                report['interferences'].append({
                    'a': r.entityOne.name, 'b': r.entityTwo.name,
                    'overlap_mm3': round(r.interferenceBody.volume * 1000, 2)})

        # Minimum distance between bodies from different top-level components (clearance check)
        mm = app.measureManager
        def top(label): return label.split('+')[0].split('/')[0]
        for (la, a), (lb, b) in itertools.combinations(solids, 2):
            if top(la) == top(lb):
                continue
            try:
                d = mm.measureMinimumDistance(a, b).value * CM_TO_MM
                if d < 5.0:  # only report close pairs
                    report['min_distances'].append({'a': la, 'b': lb, 'mm': round(d, 2)})
            except Exception:
                pass
        report['min_distances'].sort(key=lambda r: r['mm'])

        with open(os.path.join(out, 'report.json'), 'w') as f:
            json.dump(report, f, indent=2)

        # One STL per first-level component (shells, parts) for independent geometry checks
        em = design.exportManager
        for occ in root.occurrences:
            safe = ''.join(c if c.isalnum() or c in '-_' else '_' for c in occ.component.name)
            opts = em.createSTLExportOptions(occ, os.path.join(out, safe + '.stl'))
            opts.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementMedium
            em.execute(opts)

        ui.messageBox(f'Review export written to:\n{out}')
    except Exception:
        if ui:
            ui.messageBox('ExportReview failed:\n' + traceback.format_exc())
