"""
rl_settings.py - the RL settings, read from one file: rl_config.json (Log/48).

The RL modules (rl_task, beamng_cars, beamng_rl_env) take their settings from RL when
they are imported; train_beamng.py and eval_beamng.py take theirs from it too.
  * RL_CONFIG=<file> (environment variable): read another file.
  * use(path): switch to another file before those modules are imported (eval_beamng.py
    does this with the copy in the model's run folder).
  * save_copy(folder, train=...): the settings in use, written into a run folder; the
    sections given replace the file's own, so the copy shows what the run used.
  * override(section, key, value): one value changed in memory (eval_beamng.py: one car).
Keys starting with "_" are comments; RL holds everything else.
"""
import copy
import json
import os
import sys

PROJ = os.path.dirname(os.path.abspath(__file__))
PATH = os.path.abspath(os.environ.get("RL_CONFIG") or os.path.join(PROJ, "rl_config.json"))
MODULES = ("rl_task", "beamng_cars", "beamng_rl_env")


def read(path):
    """The whole file, comments included."""
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def strip(obj):
    """Without the comment keys."""
    if isinstance(obj, dict):
        return {k: strip(v) for k, v in obj.items() if not k.startswith("_")}
    return obj


_RAW = read(PATH)
RL = strip(_RAW)


def use(path):
    """Read the settings from another file. Only before the RL modules are imported: they
    copy their settings at import time. Child processes (SubprocVecEnv) follow through
    RL_CONFIG."""
    global PATH, _RAW
    path = os.path.abspath(path)
    if path == PATH:
        return
    loaded = [m for m in MODULES if m in sys.modules]
    if loaded:
        raise RuntimeError(f"switch the RL settings before importing {', '.join(loaded)}")
    _RAW = read(path)
    RL.clear()
    RL.update(strip(_RAW))
    PATH = path
    os.environ["RL_CONFIG"] = path


def override(section, key, value):
    """Change one setting in memory, before the RL modules are imported (eval_beamng.py drives
    one car instead of the training's eight). Copies written afterwards show the new value."""
    loaded = [m for m in MODULES if m in sys.modules]
    if loaded:
        raise RuntimeError(f"override the RL settings before importing {', '.join(loaded)}")
    RL[section][key] = value
    _RAW.setdefault(section, {})[key] = value


def dumps(obj, pad=""):
    """JSON as rl_config.json is laid out: one key per line, every list on one line."""
    if isinstance(obj, dict) and obj:
        inner = pad + "    "
        return ("{\n" + ",\n".join(f"{inner}{json.dumps(k)}: {dumps(v, inner)}"
                                   for k, v in obj.items()) + "\n" + pad + "}")
    return json.dumps(obj, ensure_ascii=False)


def save_copy(folder, **sections):
    """Write the settings in use, comments included, to folder/rl_config.json. Keyword
    arguments (e.g. train=vars(args)) overwrite those sections' values with the ones the
    run used. Returns the copy's path."""
    cfg = copy.deepcopy(_RAW)
    for name, values in sections.items():
        cfg.setdefault(name, {}).update(values)
    dst = os.path.join(folder, "rl_config.json")
    with open(dst, "w", encoding="utf-8") as f:
        f.write(dumps(cfg) + "\n")
    return dst
