"""Offline worker using the existing RGB trainer and sparse annotation evaluator."""
import json
from pathlib import Path
import sys
import traceback

import yaml
from .model_workbench import digest
from .vision import write_json


def eligible(candidate, baseline):
    """Conservative comparison, not a field-acceptance claim. Missing evidence blocks."""
    reasons = []
    if not candidate['positive_frames'] or not candidate['negative_frames']:
        reasons.append('held_out_positive_and_negative_samples_required')
    for key in ('covered_fraction',):
        if candidate[key] is None or baseline[key] is None or candidate[key] < baseline[key]: reasons.append(key + '_regressed_or_missing')
    for key in ('center_row_recall', 'both_boundaries_row_recall'):
        a, b = candidate[key]['5'], baseline[key]['5']
        if a is None or b is None or a <= 0 or a < b: reasons.append(key + '_regressed_or_empty')
    a, b = candidate['errors_on_covered_rows']['center'], baseline['errors_on_covered_rows']['center']
    if a is None or b is None or a > b: reasons.append('center_error_regressed_or_missing')
    a, b = candidate['negative_false_positive_rate'], baseline['negative_false_positive_rate']
    if a is None or b is None or a > b: reasons.append('negative_false_positive_regressed_or_missing')
    return reasons


def run(out):
    from d405_seam_tracking.learning import train
    from d405_seam_tracking.dataset import load_index, read_sample
    from d405_seam_tracking.contracts import load_config
    from d405_seam_tracking.round1_a import Round1APipeline
    from d405_seam_tracking.candidate_pipeline import CandidatePipeline
    from experiments.vision.scripts.evaluate_d405_annotations import evaluate
    import torch
    torch.use_deterministic_algorithms(True)
    request = json.loads((out / 'request.json').read_text())
    for path, key in [('dataset/index.json', 'dataset_sha256'), ('encoder.safetensors', 'encoder_sha256')]:
        if digest(out / path) != request[key]: raise ValueError('frozen_input_changed:' + path)
    write_json(out / 'status.json', {'status': 'running', 'phase': 'training'})
    split_group = request.get('split_group', 'capture_segment')
    weight = train(out / 'dataset/index.json', out / 'model', epochs=request['epochs'], size=(192, 256), seed=20261102,
                   rgb=True, encoder_weights_path=out / 'encoder.safetensors', split_group=split_group,
                   ignore_boundary_pixels=2, freeze_encoder_epochs=4, learning_rate=3e-4,
                   encoder_learning_rate=3e-5, horizontal_shift_fraction=.1, log_progress=True)
    base = load_config(out / 'baseline.yaml')
    config = dict(base, checkpoint=str(weight), checkpoint_sha256=digest(weight))
    (out / 'candidate.yaml').write_text(yaml.safe_dump(config))
    root, dataset = load_index(out / 'dataset/index.json')
    test = dict(dataset, samples=[r for r in dataset['samples'] if r['split'] == 'test'])
    write_json(root / 'test.json', test)
    write_json(out / 'status.json', {'status': 'running', 'phase': 'held_out_evaluation'})
    reports = {}
    for name, cfg in [('baseline', base), ('candidate', config)]:
        mode = request.get('runtime_mode', 'a')
        if mode not in ('a', 'candidate'): raise ValueError('unsupported_runtime_validation_mode')
        model = CandidatePipeline(cfg) if mode == 'candidate' else Round1APipeline(cfg)
        with (out / (name + '.jsonl')).open('x') as stream:
            for rec in test['samples']:
                frame = read_sample(root, rec)
                result = model.process(frame)
                # Sparse boundary evaluator cannot score CENTER_2D as two measured edges.
                # Count those positive rows as missing; retain detection on negative frames.
                result['runtime_valid_2d'] = result['valid_2d']
                if not rec['annotation'].get('no_seam') and len(result.get('points_2d_y_left_right', [])) < 2:
                    result = dict(result, valid_2d=False, evaluation_note='center_only_has_no_boundary_credit')
                stream.write(json.dumps(result, allow_nan=False) + '\n')
        model.close()
        reports[name] = evaluate(root / 'test.json', out / (name + '.jsonl'))
    reasons = eligible(reports['candidate']['summary'], reports['baseline']['summary'])
    verification = {'schema': 'model_verification_v1', 'base_sha256': request['base_sha256'],
                    'model_sha256': digest(weight), 'config_sha256': digest(out / 'candidate.yaml'),
                    'request_sha256': digest(out / 'request.json'), 'reports': reports, 'blocking_reasons': reasons,
                    'runtime_mode': request.get('runtime_mode', 'a'), 'field_validated': False, 'scope': ('random sample holdout within dataset' if split_group == 'sha256' else 'explicit capture-group holdout')}
    write_json(out / 'verification.json', verification)
    write_json(out / 'status.json', {'status': 'completed', 'eligible': not reasons, 'blocking_reasons': reasons,
                                     'model_sha256': digest(weight), 'verification_sha256': digest(out / 'verification.json')})


if __name__ == '__main__':
    # Linux worker dies if its owning console exits unexpectedly, including the spawn race.
    if len(sys.argv) > 2:
        import ctypes, os, signal
        if ctypes.CDLL(None).prctl(1, signal.SIGTERM) != 0: raise RuntimeError('parent_death_signal_unavailable')
        if os.getppid() != int(sys.argv[2]): sys.exit(1)
    directory = Path(sys.argv[1]).resolve()
    try: run(directory)
    except Exception as error:
        write_json(directory / 'status.json', {'status': 'failed', 'error': str(error)})
        traceback.print_exc(); sys.exit(1)
