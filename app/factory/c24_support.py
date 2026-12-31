"""C2.4 display identity and opt-in computation progress."""
import re
from contextlib import contextmanager
from contextvars import ContextVar

_progress=ContextVar("c24_progress",default=None)

def display_name(workspace,model):
    index=next(i for i,m in enumerate(workspace.ordered_models(),1) if m.model_id==model.model_id)
    return f"{index:02d} — {re.sub(r'^[0-9]+ — ', '', model.name)}"

@contextmanager
def progress_scope(callback):
    token=_progress.set(callback)
    try: yield
    finally: _progress.reset(token)

def stage_fraction(stage,done,total):
    """Fixed stage weights, not a timing prediction; stage subcounts are measured."""
    p=0. if total is None or total<=0 or done is None else max(0.,min(1.,done/total))
    if stage.startswith("Transfer"): return .98*p
    if stage.startswith("Preparing"): return 0.
    if stage.startswith("Classifying"): return .03
    if stage.startswith("Adaptive grid"): return .08+.22*p
    if stage.startswith("Adaptive lane"): return .30+.30*p
    if stage.startswith("Conform slicing"): return .08+.38*p
    if stage.startswith("Conform refinement"): return .46+.14*p
    if stage.startswith("Mesh Flow regions"): return .08+.35*p
    if stage.startswith("Mesh Flow lanes"): return .10+.45*p
    if stage.startswith("Mesh Flow route"): return .60
    if stage.startswith("Coverage"): return .65+.15*p
    if stage.startswith("Local connector"): return .82
    if stage.startswith("Contact"): return .90
    return None

def report(stage,done=None,total=None):
    callback=_progress.get()
    if callback is not None: callback(stage,done,total)
