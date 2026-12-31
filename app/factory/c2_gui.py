"""Qt bridge for C2. All publication and rendering occur on the GUI thread."""
from threading import Event
from time import monotonic

from PySide6.QtCore import QObject, Qt, QThread, QTimer, Signal, Slot
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QVBoxLayout,
)

from .c1_state import RouteState
from .c2_routes import REGIONS, Repository, generate, local_cache_key, reinstance
from .c22_transfers import (
    CellGeometry,
    Transfer,
    capture_cell,
    plan_pair,
    route_identity,
)
from .c24_support import display_name, progress_scope, stage_fraction
from .region_edits import apply_region_edits, selection_token


class Worker(QThread):
    result_ready=Signal(object)
    model_started=Signal(str,int,int)
    progress=Signal(int,int)
    planning_transfers=Signal()
    activity=Signal(str,str,object,object)
    estimate=Signal(int,int)
    transfer_ready=Signal(object,object)
    def __init__(self,jobs,parent,cell=None,prior=(),order=(),cell_error=''):
        super().__init__(parent); self.jobs=jobs; self.results={}; self.errors={}
        self.cell=cell; self.prior=tuple(prior); self.order=tuple(order); self.transfer_error=cell_error
        self.transfers=(); self.transfer_routes=(); self.transfer_planned=False
        self._ack=Event(); self._accepted=False
    def acknowledge(self,accepted):
        self._accepted=bool(accepted); self._ack.set()
    def wait_for_publication(self):
        while not self._ack.wait(.05):
            if self.isInterruptionRequested(): return False
        return self._accepted
    def run(self):
        cancel=self.isInterruptionRequested
        ready={r.model_id:r for r in self.prior}
        active=set(ready)|{j.model_id for j in self.jobs}
        order=tuple(mid for mid in self.order if mid in active)
        pairs=tuple(zip(order[:-1],order[1:]))
        planned={}; geom=None; completed=0
        from threading import Lock
        progress_lock=Lock(); fractions={}
        total=len(self.jobs)+len(pairs)
        def update(unit,fraction):
            with progress_lock:
                fractions[unit]=max(fractions.get(unit,0.),fraction)
                self.estimate.emit(round(1000*sum(fractions.values())),max(1,total*1000))
        def notify(mid):
            last=[0.,None]
            def callback(stage,done,total):
                if cancel(): raise InterruptedError("Cancelled")
                now=monotonic()
                if stage!=last[1] or now-last[0]>=.10:
                    self.activity.emit(mid,stage,done,total); last[:]=[now,stage]
                    fraction=stage_fraction(stage,done,total)
                    if fraction is not None: update(mid,fraction)
            return callback
        def plan_available():
            nonlocal geom,completed
            for a,b in pairs:
                if cancel(): return
                if (a,b) in planned or a not in ready or b not in ready: continue
                self.planning_transfers.emit()
                try:
                    if self.cell is None: raise ValueError(self.transfer_error or 'Cell snapshot unavailable')
                    if geom is None: geom=CellGeometry(self.cell,cancel)
                    with progress_scope(notify(a+' → '+b)):
                        t=plan_pair(ready[a],ready[b],geom)
                except InterruptedError: return
                except Exception as exc: t=Transfer(a,b,None,0.,str(exc))
                if cancel(): return
                planned[a,b]=t; completed+=1; update(a+" → "+b,1.)
                self.transfer_ready.emit(t,route_identity((ready[a],ready[b])))
                self.progress.emit(completed,total)
        def compute(job):
            with progress_scope(notify(job.model_id)):
                return generate(job,cancel)
        def publish(job,result):
            nonlocal completed
            if cancel(): return
            self._ack.clear(); self._accepted=False; self.result_ready.emit(result)
            if self.wait_for_publication():
                self.results[job.model_id]=result; ready[job.model_id]=result
            elif not cancel(): self.errors[job.model_id]='GUI rejected result publication'
            completed+=1; update(job.model_id,1.); self.progress.emit(completed,total)
            plan_available()
        def failure(job,exc):
            nonlocal completed
            self.errors[job.model_id]=f'{type(exc).__name__}: {exc}'
            completed+=1; update(job.model_id,1.); self.progress.emit(completed,total)
        cache={}
        for index,job in enumerate(self.jobs):
            if cancel(): break
            self.model_started.emit(job.model_id,index+1,len(self.jobs))
            try:
                key=local_cache_key(job)
                if key in cache: result=reinstance(job,cache[key])
                else:
                    result=compute(job)
                    if len(cache)>=8: cache.pop(next(iter(cache)))
                    cache[key]=result
                publish(job,result)
            except InterruptedError: break
            except Exception as exc: failure(job,exc)
        if cancel(): return
        plan_available()
        for a,b in pairs:
            if (a,b) not in planned:
                planned[a,b]=Transfer(a,b,None,0.,'Adjacent workpiece route unavailable'); completed+=1; update(a+' → '+b,1.)
        self.transfers=tuple(planned[p] for p in pairs)
        self.transfer_routes=route_identity(tuple(ready[mid] for mid in self.order if mid in ready))
        self.transfer_planned=True; self.progress.emit(total,total)
        self.estimate.emit(max(1,total*1000),max(1,total*1000))

class RouteUI(QObject):
    def __init__(self,controller,layout):
        super().__init__(controller); self.c=controller; self.repo=Repository(controller.workspace.c1)
        self.worker=None; self.ticket=None; self.actors={}; self.scene=None
        self.transfers=(); self.transfer_key=None; self.transfer_error=''; self.transfer_actor=None; self.transfer_render_key=None; self.pair_keys={}
        self.selected=QPushButton('Generate Selected'); self.all=QPushButton('Generate All')
        self.regions=QPushButton('Paint Regions / Direction'); self.cancel=QPushButton('Cancel Generation'); self.clear=QPushButton('Clear Paths')
        self.arrows=QCheckBox('Direction arrows'); self.arrows.setChecked(False)
        self.connections=QCheckBox('Connections'); self.connections.setChecked(True)
        self.coverage=QCheckBox('Coverage')
        self.report=QPushButton('Coverage Report')
        self.stats=QLabel('Geometric previews only'); self.stats.setWordWrap(True)
        self.progress=QProgressBar(); self.progress.hide(); self.cancel.hide()
        self.progress.setFormat("Overall work estimate: %p%")
        self.stage_progress=QProgressBar(); self.stage_progress.hide()
        self.stage_progress.setFormat("Stage: %p%")
        self.job_label=QLabel(); self.job_label.setWordWrap(True); self.job_label.hide()
        buttons=QGridLayout(); buttons.setSpacing(3); layout.addLayout(buttons)
        buttons.addWidget(self.regions,0,0,1,2); buttons.addWidget(self.selected,1,0); buttons.addWidget(self.all,1,1)
        buttons.addWidget(self.clear,2,0); buttons.addWidget(self.report,2,1)
        toggles=QGridLayout(); toggles.setSpacing(3); layout.addLayout(toggles)
        toggles.addWidget(self.arrows,0,0); toggles.addWidget(self.connections,0,1)
        toggles.addWidget(self.coverage,1,0)
        for w in (self.job_label,self.progress,self.stage_progress,self.cancel,self.stats): layout.addWidget(w)
        self.selected.clicked.connect(lambda: self.start(False)); self.all.clicked.connect(lambda: self.start(True))
        self.regions.clicked.connect(self.configure); self.cancel.clicked.connect(self.stop); self.clear.clicked.connect(self.clear_paths)
        self.arrows.toggled.connect(self.sync); self.connections.toggled.connect(self.sync); self.coverage.toggled.connect(self.sync); self.report.clicked.connect(self.show_report)
    def configure(self):
        c=self.c; w=c.workspace
        if c.busy or not w.selected_ids: return
        selected=[m for m in w.ordered_models() if m.model_id in w.selected_ids]
        token=selection_token(w)
        m=selected[0]; d=QDialog(c.window); d.setWindowTitle('Paint regions — selected workpieces'); l=QVBoxLayout(d)
        l.addWidget(QLabel('Only edited fields apply to selected workpieces; directions are local.'))
        edit_regions=QCheckBox('Change regions'); edit_regions.setChecked(len({frozenset(x.regions) for x in selected})==1); l.addWidget(edit_regions)
        auto=QCheckBox('Automatic — all six directions'); auto.setChecked(not m.regions); l.addWidget(auto)
        checks={}
        for name in REGIONS:
            b=QCheckBox(name); b.setChecked(not m.regions or name in m.regions); b.setEnabled(not auto.isChecked()); l.addWidget(b); checks[name]=b
        def update_regions(*_):
            auto.setEnabled(edit_regions.isChecked())
            for b in checks.values(): b.setEnabled(edit_regions.isChecked() and not auto.isChecked())
        auto.toggled.connect(update_regions); edit_regions.toggled.connect(update_regions); update_regions()
        l.addWidget(QLabel('Adaptive / Conform direction (Mesh Flow automatic)'))
        direction=QComboBox(); direction.addItems(['horizontal','vertical']); direction.setCurrentText(m.settings.direction if m.settings.direction in ('horizontal','vertical') else 'horizontal'); l.addWidget(direction)
        sweep=QComboBox(); sweep.addItems(['CW','CCW']); sweep.setCurrentText(m.settings.sweep); l.addWidget(sweep)
        for control, field in ((direction,'direction'),(sweep,'sweep')):
            if len({getattr(x.settings,field) for x in selected})>1:
                control.insertItem(0,'Mixed — unchanged'); control.setCurrentIndex(0)
        initial=(auto.isChecked(),frozenset(n for n,b in checks.items() if b.isChecked()),direction.currentText(),sweep.currentText())
        buttons=QDialogButtonBox(QDialogButtonBox.StandardButton.Ok|QDialogButtonBox.StandardButton.Cancel); l.addWidget(buttons); buttons.rejected.connect(d.reject)
        def accept_regions():
            if edit_regions.isChecked() and not auto.isChecked() and not any(b.isChecked() for b in checks.values()):
                QMessageBox.warning(d,'Regions','Select at least one region.'); return
            d.accept()
        buttons.accepted.connect(accept_regions)
        if not d.exec(): return
        if c.busy or getattr(c,'closing',False): return
        now=(auto.isChecked(),frozenset(n for n,b in checks.items() if b.isChecked()),direction.currentText(),sweep.currentText())
        names=(set() if now[0] else set(now[1])) if edit_regions.isChecked() and (now[:2]!=initial[:2] or len({frozenset(x.regions) for x in selected})>1) else None
        try:
            apply_region_edits(w,token,regions=names,
                direction=now[2] if now[2]!=initial[2] and now[2] in ('horizontal','vertical') else None,
                sweep=now[3] if now[3]!=initial[3] and now[3] in ('CW','CCW') else None)
        except ValueError as exc:
            QMessageBox.warning(c.window,'Path settings changed',str(exc)); return
        c.refresh()
    def start(self,all_models):
        from time import perf_counter
        clicked_at=perf_counter()
        c=self.c; w=c.workspace
        if c.closing or c.busy: return
        ok,reason=c.generation_eligibility()
        if not ok: QMessageBox.warning(c.window,'Generation blocked',reason); return
        from app.robot.robot_profile import get_active_profile
        ticket=None; jobs=None
        try:
            models=tuple(m for m in w.ordered_models() if all_models or m.model_id in w.selected_ids)
            profile=get_active_profile(); w.c1.set_profile(profile); self.repo.prune()
            all_workpieces=tuple(w.ordered_models()); scheduled={m.model_id for m in models}
            prior=tuple(r for m in all_workpieces if m.model_id not in scheduled
                        for r in (self.repo.current(m.model_id),) if r is not None)
            cell=None; cell_error=''
            if len(all_workpieces)>1:
                try: cell=capture_cell(all_workpieces,profile)
                except (ValueError,TypeError,AttributeError,IndexError) as exc:
                    cell_error='Cell snapshot unavailable: '+str(exc)
            ticket,jobs=self.repo.begin(models,profile)
            self.reset_transfers()
            worker=Worker(jobs,self,cell,prior,tuple(m.model_id for m in all_workpieces),cell_error)
            self.ticket=ticket; self.worker=worker
            self._generation_started_at=clicked_at
            self._generation_batch_timing=None
            queued=Qt.ConnectionType.QueuedConnection
            worker.finished.connect(self.finished,queued); worker.result_ready.connect(self.result_ready,queued)
            worker.model_started.connect(self.model_started,queued); worker.progress.connect(self.batch_progress,queued)
            worker.planning_transfers.connect(self.planning_transfers,queued)
            worker.activity.connect(self.activity,queued); worker.transfer_ready.connect(self.transfer_ready,queued)
            worker.estimate.connect(self.estimated_progress,queued)
            self.progress.setRange(0,1000); self.progress.setValue(0); self.stage_progress.setRange(0,0)
            c.refresh(); worker.start()
        except Exception as exc:
            if ticket is not None and jobs is not None:
                self.repo.finish(ticket,jobs,{}, {},True)
            if self.worker is not None:
                self.worker.deleteLater(); self.worker=None
            self.ticket=None; c.refresh()
            QMessageBox.warning(c.window,'Generation blocked',str(exc))
    @Slot(object)
    def result_ready(self,result):
        w=self.worker; c=self.c
        if w is None or self.sender() is not w: return
        accepted=False
        try:
            if c.closing: return
            from app.robot.robot_profile import get_active_profile
            try: c.workspace.c1.set_profile(get_active_profile())
            except (TypeError,ValueError): self.stop(); return
            accepted=self.repo.publish(self.ticket,w.jobs,result)
            if accepted:
                # Avoid full workspace/fixture refresh for each individual route.
                # Render immediately, keeping all previously published actors.
                self.sync()
        finally:
            # Release only after an event-loop turn; cancellation/shutdown breaks
            # the worker wait even if this queued callback is never delivered.
            QTimer.singleShot(0,lambda w=w,accepted=accepted:w.acknowledge(accepted))
    @Slot(str,int,int)
    def model_started(self,mid,index,total):
        if self.sender() is not self.worker or self.c.closing: return
        try: name=display_name(self.c.workspace,self.c.workspace.get(mid))
        except KeyError: name=mid
        self.job_label.setText(f'{index}/{total}: {name}')
    @Slot(int,int)
    def batch_progress(self,completed,total):
        if self.sender() is not self.worker or self.c.closing: return
        self.progress.setToolTip(f'{completed}/{total} route and transfer units processed')
    @Slot(int,int)
    def estimated_progress(self,completed,total):
        if self.sender() is not self.worker or self.c.closing: return
        self.progress.setRange(0,total); self.progress.setValue(min(completed,total))
    @Slot()
    def planning_transfers(self):
        if self.sender() is self.worker and not self.c.closing:
            self.job_label.setText('Planning inter-workpiece connections…')
    @Slot(str,str,object,object)
    def activity(self,mid,stage,done,total):
        if self.sender() is not self.worker or self.c.closing: return
        if self.worker.isInterruptionRequested(): return
        try: label=" → ".join(display_name(self.c.workspace,self.c.workspace.get(x)) for x in mid.split(" → "))
        except (KeyError,StopIteration): label=mid
        self.job_label.setText(f'{label}: {stage}')
        if total is None or total<=0: self.stage_progress.setRange(0,0)
        else: self.stage_progress.setRange(0,total); self.stage_progress.setValue(done)
    @Slot(object,object)
    def transfer_ready(self,transfer,identity):
        if self.sender() is not self.worker or self.c.closing or self.worker.isInterruptionRequested(): return
        if not self.repo._ticket_current(self.ticket) or self.repo.state.cancelled: return
        current=self.current_transfer_key(); identities=set(current[2])
        if not all(item in identities for item in identity): return
        pair=(transfer.source,transfer.target); self.pair_keys[pair]=(current[:2],identity)
        self.transfers=tuple(t for t in self.transfers if (t.source,t.target)!=pair)+(transfer,)
        self.transfer_key=current; self.sync()
    def current_transfer_key(self):
        w=self.c.workspace
        ready=tuple(r for m in w.ordered_models() for r in (self.repo.current(m.model_id),) if r is not None)
        return (w.c1.cell,w.c1.profile,route_identity(ready))
    def reset_transfers(self):
        self.transfers=(); self.transfer_key=None; self.transfer_error=''; self.pair_keys={}
    @Slot()
    def finished(self):
        w=self.worker
        if w is None or self.sender() is not w: return
        c=self.c
        from app.robot.robot_profile import get_active_profile
        try: c.workspace.c1.set_profile(get_active_profile())
        except (TypeError,ValueError): c.workspace.c1.cancel()
        current=self.repo.finish(self.ticket,w.jobs,w.results,w.errors,w.isInterruptionRequested(),c.closing)
        if current and w.transfer_planned and not c.closing and not w.isInterruptionRequested():
            key=self.current_transfer_key()
            if key[2]==w.transfer_routes:
                self.transfers=w.transfers; self.transfer_error=w.transfer_error; self.transfer_key=key
        self.worker=None; self.ticket=None; w.deleteLater()
        if not c.closing: c.refresh()
        if current and not c.closing and not w.isInterruptionRequested() and not w.errors and getattr(self,'_generation_started_at',None) is not None:
            from time import perf_counter
            self._generation_batch_timing=(perf_counter()-self._generation_started_at, tuple(w.results.values()))
    def stop(self):
        if self.worker is not None:
            self.repo.state.cancel(); self.worker.requestInterruption(); self.reset_transfers(); self.cancel.setEnabled(False)
            self.job_label.setText('Cancelling after current native operation…')
    def shutdown(self):
        w=self.worker
        if w is not None:
            self.stop(); w.wait(); self.repo.finish(self.ticket,w.jobs,{}, {},True,True); self.worker=None; self.ticket=None; w.deleteLater()
    def clear_paths(self):
        if not self.c.busy: self.repo.clear(); self.reset_transfers(); self.c.refresh()
    def sync(self,*_):
        c=self.c; w=c.workspace
        from app.robot.robot_profile import get_active_profile
        try: self.repo.state.set_profile(get_active_profile())
        except (TypeError,ValueError): self.reset_transfers()
        self.repo.prune(); busy=c.busy
        models=w.ordered_models(); eligible=w.generation_eligibility()[0] if models else False
        if self.transfer_key is not None and (not eligible or self.transfer_key!=self.current_transfer_key()):
            if self.worker is not None and eligible:
                current=self.current_transfer_key(); identities=set(current[2])
                self.transfers=tuple(t for t in self.transfers if (t.source,t.target) in self.pair_keys and self.pair_keys[t.source,t.target][0]==current[:2] and all(i in identities for i in self.pair_keys[t.source,t.target][1]))
                self.transfer_key=current if self.transfers else None
            else: self.reset_transfers()
        self.selected.setEnabled(not busy and eligible and bool(w.selected_ids))
        self.all.setEnabled(not busy and eligible and bool(models))
        self.regions.setEnabled(not busy and bool(w.selected_ids)); self.clear.setEnabled(not busy and bool(self.repo.results))
        active=self.worker is not None
        self.cancel.setVisible(active); self.progress.setVisible(active); self.stage_progress.setVisible(active); self.job_label.setVisible(active)
        self.cancel.setEnabled(active and not self.worker.isInterruptionRequested())
        ready=[self.repo.current(m.model_id) for m in models]; ready=[r for r in ready if r is not None]
        failed=sum(w.c1.route_states.get(m.model_id)==RouteState.FAILED for m in models)
        self.report.setEnabled(bool(models))
        connection_text=''
        if self.transfer_key is not None and (len(ready)>1 or self.transfers):
            valid=sum(t.points is not None for t in self.transfers)
            connection_text=f' · {valid}/{max(len(ready)-1,len(self.transfers))} transfers'
        measured=[r for r in ready if r.coverage is not None]
        area=sum(r.eligible_area for r in measured)
        coverage_text=(f'\n{100*sum(r.covered_area for r in measured)/area:.1f}% estimated ({len(measured)}/{len(models)} measured)' if area>0 else '')
        self.stats.setText(f'{len(ready)}/{len(models)} routes ready' + (f' · {failed} failed' if failed else '')+connection_text+coverage_text+'\nGeometric preview only')
        self.render()
    def show_report(self,*_):
        w=self.c.workspace; models=w.ordered_models()
        lines=['Geometric coverage estimate only; no deposition or robot safety certification.']
        timing=getattr(self,'_generation_batch_timing',None)
        if timing and timing[1] and all(self.repo.current(r.model_id) is r for r in timing[1]):
            lines.append(f'Last generation batch time: {timing[0]:.2f} seconds ({len(timing[1])} workpieces)')
        def summary(label,group):
            current=[self.repo.current(m.model_id) for m in group]
            known=[r for r in current if r is not None and r.coverage is not None]
            eligible=sum(r.eligible_area for r in known); covered=sum(r.covered_area for r in known)
            lines.append(f'{label}: {100*covered/eligible:.2f}% area-weighted' if eligible else f'{label}: unavailable')
            lines.append(f'  {len(known)}/{len(group)} workpieces with current coverage; missing/stale estimates excluded from aggregate.')
        summary('All workpieces',models)
        selected=[m for m in models if m.model_id in w.selected_ids]
        if selected: summary('Selected workpieces',selected)
        for m in models:
            r=self.repo.current(m.model_id); state=w.c1.route_states.get(m.model_id,RouteState.EMPTY)
            lines.extend(['',f'{display_name(w,m)} — {state.value}'])
            if r is None:
                if m.model_id in self.repo.errors: lines.append(self.repo.errors[m.model_id])
                continue
            lines.append(f'Passes {sum(s.gun_on for s in r.local)} | Paint {r.paint_length/1000:.2f} m | Transit {r.transit_length/1000:.2f} m')
            area_label='Eligible' if r.coverage_states is not None else 'Candidate'
            lines.append(f'Requested {r.requested_area/1e6:.4f} m² | {area_label} {r.eligible_area/1e6:.4f} m² | Excluded/uncertain {r.excluded_area/1e6:.4f} m²')
            if r.coverage is not None:
                lines.append(f'Coverage {r.coverage:.2f}% | Covered {r.covered_area/1e6:.4f} m² | Uncovered {(r.eligible_area-r.covered_area)/1e6:.4f} m²')
            else: lines.append('Coverage unavailable; candidate area may not be visibility-filtered.')
            lines.extend(r.diagnostics)
        ready=[r for m in models for r in (self.repo.current(m.model_id),) if r is not None]
        paint=sum(r.paint_length for r in ready); intra=sum(r.transit_length for r in ready)
        inter=sum(t.length_mm for t in self.transfers if t.points is not None)
        lines.extend(['','Combined geometric path distances',f'Paint: {paint/1000:.2f} m | Local transit: {intra/1000:.2f} m | Inter-workpiece transit: {inter/1000:.2f} m',f'Known path length: {(paint+intra+inter)/1000:.2f} m (excludes unresolved gaps)'])
        if self.transfer_error: lines.append('Transfer planning unavailable: '+self.transfer_error)
        elif len(ready)>1 and self.transfer_key is None: lines.append('Inter-workpiece transfers not planned/current.')
        names={m.model_id:display_name(w,m) for m in models}
        for t in self.transfers:
            label=f'{names.get(t.source,t.source)} → {names.get(t.target,t.target)}'
            lines.append(label+ (f': {t.length_mm/1000:.2f} m · gun OFF · geometric clearance' if t.points is not None else ': unresolved — '+t.reason))
            if t.points is not None and t.reason: lines.append('  '+t.reason)
            if t.points is not None and t.reference_length_mm is not None: lines.append(f'  Original candidate {t.reference_length_mm/1000:.2f} m → chosen {t.length_mm/1000:.2f} m')
            if t.candidate_count: lines.append(f'  Candidates evaluated: {t.candidate_count}' + (' (search budget reached)' if t.search_limited else ''))
        d=QDialog(self.c.window); d.setWindowTitle('Factory Coverage / Route Report'); d.resize(780,520)
        layout=QVBoxLayout(d); text=QPlainTextEdit(); text.setReadOnly(True); text.setPlainText('\n'.join(lines)); layout.addWidget(text)
        buttons=QDialogButtonBox(QDialogButtonBox.StandardButton.Close); buttons.rejected.connect(d.reject); layout.addWidget(buttons); d.exec()
    def render(self):
        scene=self.c.scene
        if scene is None: return
        if scene is not self.scene: self.scene=scene; self.actors={}; self.transfer_actor=None; self.transfer_render_key=None
        import numpy as np
        import pyvista as pv

        from app.ui.coverage_display import coverage_surface
        from app.ui.viewer import _travel_arrow_segments
        def arrow_lines(items):
            heads=[]
            for points,normals in items:
                heads.extend(_travel_arrow_segments(points,normals,None,50.))
            if not heads: return None
            # Cap the number of arrowheads per category, including many short passes.
            stride=max(1,(len(heads)+499)//500); heads=heads[::stride]
            poly=pv.PolyData(); poly.points=np.concatenate(heads)
            poly.lines=np.asarray([[3,3*i,3*i+1,3*i+2] for i in range(len(heads))],dtype=np.int64).ravel()
            return poly
        from app.ui.mesh_display_helpers import apply_mesh_style
        desired={}; workspace=self.c.workspace
        if workspace.generation_eligibility()[0]:
            for m in workspace.ordered_models():
                r=self.repo.current(m.model_id)
                if not m.visible or r is None: continue
                show_cov=self.coverage.isChecked() and r.coverage_states is not None
                flags=(self.arrows.isChecked(),self.connections.isChecked(),show_cov,scene._colors.get('mesh_display','solid'))
                desired[m.model_id]=(r,flags)
        changed=False
        for mid,(r,flags,actors) in tuple(self.actors.items()):
            wanted=desired.get(mid)
            if wanted is None or wanted[0] is not r or wanted[1]!=flags:
                for actor in actors: scene.plotter.remove_actor(actor,render=False)
                del self.actors[mid]; changed=True
        for mid,(r,flags) in desired.items():
            if mid in self.actors: continue
            actors=[]
            try:
                for category,color,visible in (('paint','#16a34a',True),('transit','#d97706',flags[1])):
                    if not visible: continue
                    segments=[s.points for s in r.world if ('paint' if s.gun_on else 'transit')==category]
                    if not segments: continue
                    pts=np.concatenate(segments); cells=[]; offset=0
                    for p in segments: cells.extend([len(p),*range(offset,offset+len(p))]); offset+=len(p)
                    poly=pv.PolyData(); poly.points=pts; poly.lines=np.asarray(cells,dtype=np.int64)
                    actors.append(scene.plotter.add_mesh(poly,color=color,line_width=2,reset_camera=False,render=False,pickable=False,name=f'factory:c21:{mid}:{category}'))
                    if flags[0]:
                        heads=arrow_lines((seg.points,seg.normals if seg.gun_on else None) for seg in r.world if ('paint' if seg.gun_on else 'transit')==category)
                        if heads is not None:
                            actors.append(scene.plotter.add_mesh(heads,color=color,line_width=2,reset_camera=False,render=False,pickable=False,name=f'factory:c25:{mid}:{category}:arrows'))
                if flags[2]:
                    m=workspace.get(mid)
                    surface=coverage_surface(m.geometry.trimesh_mesh,r.coverage_states)
                    actor=scene.plotter.add_mesh(surface,scalars='coverage_rgb',rgb=True,preference='cell',reset_camera=False,render=False,pickable=False,name=f'factory:c21:{mid}:coverage')
                    actors.append(actor); actor.user_matrix=m.transform; actor.SetPickable(False)
                    # Keep the original source actor pickable. Shift only the overlay depth.
                    mapper=actor.GetMapper(); mapper.SetResolveCoincidentTopologyToPolygonOffset()
                    mapper.SetRelativeCoincidentTopologyPolygonOffsetParameters(0.,-2.)
                    apply_mesh_style(actor,flags[3])
                self.actors[mid]=(r,flags,actors); changed=True
            except Exception as exc:
                for actor in actors: scene.plotter.remove_actor(actor,render=False)
                self.stats.setText('Preview rendering unavailable: see console')
                print(f'Factory preview rendering: {type(exc).__name__}: {exc}',flush=True)
        visible_ids={m.model_id for m in workspace.ordered_models() if m.visible}
        shown=tuple(i for i,t in enumerate(self.transfers) if t.points is not None and t.source in visible_ids and t.target in visible_ids) if self.connections.isChecked() else ()
        key=(self.transfer_key,self.arrows.isChecked(),tuple((self.transfers[i].source,self.transfers[i].target,id(self.transfers[i])) for i in shown))
        if key!=self.transfer_render_key:
            if self.transfer_actor is not None:
                scene.plotter.remove_actor(self.transfer_actor,render=False); self.transfer_actor=None; changed=True
            if shown:
                pts=[]; cells=[]; offset=0
                for i in shown:
                    p=self.transfers[i].points; pts.append(p); cells.extend([len(p),*range(offset,offset+len(p))]); offset+=len(p)
                if self.arrows.isChecked():
                    heads=arrow_lines((self.transfers[i].points,None) for i in shown)
                    if heads is not None:
                        pts.append(np.asarray(heads.points)); cells.extend((heads.lines.reshape(-1,4)+np.array([0,offset,offset,offset])).ravel().tolist())
                poly=pv.PolyData(); poly.points=np.concatenate(pts); poly.lines=np.asarray(cells,dtype=np.int64)
                try:
                    self.transfer_actor=scene.plotter.add_mesh(poly,color='#2563eb',line_width=3,reset_camera=False,render=False,pickable=False,name='factory:c22:transfers')
                    changed=True
                except Exception as exc:
                    print(f'Factory transfer rendering: {type(exc).__name__}: {exc}',flush=True)
                    key=None
            self.transfer_render_key=key
        if changed: scene.plotter.render()
