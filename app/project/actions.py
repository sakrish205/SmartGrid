"""Mode-specific committed-action and one-step undo state machine.
Caller supplies detached immutable snapshots and transactional restore callback.
"""
from dataclasses import dataclass
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class SaveTicket:
    project_id: str
    mode: str
    destination: Path
    epoch: int
    revision: int
    state: Any

class ActionState:
    def __init__(self, project_id, mode, state, destination=None, revision=0):
        if mode not in ('standard','factory'): raise ValueError('Invalid workspace mode')
        self.project_id=project_id; self.mode=mode;self.state=state
        self.destination=Path(destination).resolve() if destination else None
        self.revision=revision;self.saved_revision=revision;self.epoch=0
        self.undo_record=None;self.pending=None;self.autosave=True

    @property
    def dirty(self):return self.revision>self.saved_revision

    def commit(self, state, *, category='edit', undoable=True):
        if category in ('export','noop'):return False
        if undoable:self.undo_record=(category,self.state)
        self.state=state;self.revision+=1;return True

    def undo(self,restore):
        if self.undo_record is None:return False
        _,previous=self.undo_record
        # Preserve later view-only edits by providing an application-specific
        # restore function; it can return a merged detached restored state.
        restored=restore(previous,self.state)
        self.state=restored;self.undo_record=None;self.revision+=1;return True

    def start_save(self,manual=False):
        if self.pending is not None or self.destination is None or not self.dirty or not (manual or self.autosave):return None
        self.pending=SaveTicket(self.project_id,self.mode,self.destination,self.epoch,self.revision,self.state)
        return self.pending

    def finish_save(self,ticket,success):
        if ticket is not self.pending:return False
        self.pending=None
        if (ticket.project_id,ticket.mode,ticket.destination,ticket.epoch)!=(self.project_id,self.mode,self.destination,self.epoch):return False
        if success:self.saved_revision=max(self.saved_revision,ticket.revision)
        return True

    def bind_saved_destination(self,destination,revision):
        if self.pending is not None:raise RuntimeError('Resolve pending save before changing destination')
        if not 0<=revision<=self.revision:raise ValueError('Invalid saved revision')
        self.destination=Path(destination).resolve();self.epoch+=1;self.saved_revision=revision
