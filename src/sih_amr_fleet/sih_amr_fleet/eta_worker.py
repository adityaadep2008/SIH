"""Run the verified ML handoff in its own Python environment."""

from contextlib import redirect_stdout
from hashlib import sha256
import json
from pathlib import Path
import runpy
import sys


HANDOFF_HASHES = {
    'final_eta_pipeline.pkl': '1d06c58e9a3e2d2eb10a77300f24d09f3ca877d5b638b32418bf14643d3df087',
    'inference.py': '394978449a85783702a246dcd2d1572dbfbfd5e2c388ba10c364a7a9a685c532',
    'model_metadata.json': '3762b22c9f2075ab67151b8f69edcda6af74f910ca7e31ab56f5323c6d86bb94',
}


def main():
    model_dir = Path(sys.argv[1])
    for name, expected in HANDOFF_HASHES.items():
        if sha256((model_dir / name).read_bytes()).hexdigest() != expected:
            raise ValueError(f'Unexpected ETA handoff checksum for {name}')
    with redirect_stdout(sys.stderr):
        predict = runpy.run_path(str(model_dir / 'inference.py'))['predict_eta']
    for line in sys.stdin:
        try:
            with redirect_stdout(sys.stderr):
                result = predict(json.loads(line))
            response = json.dumps(result, allow_nan=False)
        except Exception as error:
            print(f'ETA inference: {error}', file=sys.stderr)
            response = json.dumps({'error': type(error).__name__})
        print(response, flush=True)


if __name__ == '__main__':
    main()
