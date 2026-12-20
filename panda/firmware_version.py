"""Content-hashed Panda firmware identity, independent of unrelated openpilot commits."""
import hashlib
from pathlib import Path


def firmware_source_version(panda_root: Path, safety_root: Path) -> str:
  inputs: list[tuple[str, Path]] = []
  for label, directory in (
    ('board', panda_root / 'board'),
    ('safety', safety_root),
  ):
    if not directory.is_dir():
      raise FileNotFoundError(directory)
    for path in directory.rglob('*'):
      relative = path.relative_to(directory)
      if any(part in ('obj', '__pycache__', 'tests') for part in relative.parts):
        continue
      suffixes = ('.c', '.h', '.s', '.ld', '.py') if 'crypto' in relative.parts else ('.c', '.h', '.s', '.ld')
      if path.is_file() and (path.suffix.lower() in suffixes or path.name == 'SConscript'):
        inputs.append((f'{label}/{relative.as_posix()}', path))
  for name in ('SConscript', 'SConstruct', 'firmware_version.py', 'board/crypto/certs/debug.pub', 'board/crypto/certs/release.pub'):
    p = panda_root / name
    if p.is_file():
      inputs.append((name, p))
  digest = hashlib.sha256()
  for name, path in sorted(inputs):
    digest.update(name.encode() + b'\0')
    digest.update(hashlib.sha256(path.read_bytes().replace(b'\r', b'')).digest())
  return digest.hexdigest()[:12]
