"""Integrated non-modal Factory setup, individual settings and review worker."""
from dataclasses import replace
from PySide6.QtCore import QThread, Signal, Qt, QSize
from PySide6.QtWidgets import (QWidget,QDialog,QVBoxLayout,QHBoxLayout,QFormLayout,
    QLabel,QComboBox,QSpinBox,QDoubleSpinBox,QCheckBox,QDialogButtonBox,QPushButton,
    QToolButton,QAbstractSpinBox,QTabWidget,QScrollArea,QFrame,QSizePolicy,QMessageBox)
from app.ui.ribbon import _BTN_CSS, _CHK_CSS, _SPIN_CSS
from .layout import LayoutConfig
from .mounting import MountSpec
from .validation import validate_layout, Report, Status, Finding


class SpinField(QWidget):
    """Reuse Phase A5.1 dark-grey arrow icons; native keyboard/wheel editing stays."""
    def __init__(self,value,lo,hi,suffix=' mm',step=10.,integer=False,parent=None):
        super().__init__(parent)
        from .controller import _quantity_arrow_icon
        row=QHBoxLayout(self); row.setContentsMargins(0,0,0,0); row.setSpacing(1)
        self.spin=QSpinBox() if integer else QDoubleSpinBox()
        if not integer: self.spin.setDecimals(1)
        self.spin.setRange(lo,hi); self.spin.setSingleStep(step)
        self.spin.setSuffix(suffix); self.spin.setValue(value)
        self.spin.setButtonSymbols(QAbstractSpinBox.ButtonSymbols.NoButtons)
        self.spin.setKeyboardTracking(False)
        self.spin.setStyleSheet(_SPIN_CSS)
        row.addWidget(self.spin,1)
        arrows=QVBoxLayout(); arrows.setContentsMargins(0,0,0,0); arrows.setSpacing(0)
        for delta in (1,-1):
            button=QToolButton(self)
            button.setIcon(_quantity_arrow_icon(delta)); button.setIconSize(QSize(12,12))
            button.setFixedSize(20,15); button.setAutoRepeat(True)
            button.setStyleSheet(_BTN_CSS); button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            button.setAccessibleName('Increase value' if delta>0 else 'Decrease value')
            button.clicked.connect(lambda _=False,d=delta:self._step(d))
            arrows.addWidget(button)
        row.addLayout(arrows)
        self.setFocusProxy(self.spin)

    def _step(self,delta):
        self.spin.interpretText()
        if delta>0: self.spin.stepUp()
        else: self.spin.stepDown()

    def value(self):
        self.spin.interpretText(); return self.spin.value()

    def setValue(self,value): self.spin.setValue(value)
    def setRange(self,lo,hi): self.spin.setRange(lo,hi)
    def setSpecialValueText(self,text): self.spin.setSpecialValueText(text)


def _check(text,checked=False):
    w=QCheckBox(text); w.setChecked(checked); w.setStyleSheet(_CHK_CSS); return w


def _note(text=''):
    label=QLabel(text); label.setWordWrap(True); return label


def _form(layout):
    form=QFormLayout(); form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)
    form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
    form.setVerticalSpacing(5); layout.addLayout(form); return form


class MountEditor(QWidget):
    """Editable draft, bound to the current workpiece selection by SetupPanel."""
    changed=Signal()
    SIDES=('Automatic','BOTTOM','TOP','FRONT','REAR','LEFT','RIGHT')
    def __init__(self,parent=None):
        super().__init__(parent); self.seed=None; self._loading=False
        layout=QVBoxLayout(self); layout.setContentsMargins(0,0,0,0); layout.setSpacing(5)
        form=_form(layout)
        self.side=QComboBox(); self.side.addItems(self.SIDES); form.addRow('Mounting face',self.side)
        self.stand=QComboBox(); self.stand.addItems(['Pedestal','Dual post','Frame']); form.addRow('Stand',self.stand)
        self.height=SpinField(800.,1.,1e7); form.addRow('Height',self.height)
        self.height.setToolTip('Floor to the selected contact point, not the lowest point of the workpiece.')
        self.axes=[]
        for label in ('Roll X','Pitch Y','Yaw Z'):
            field=SpinField(0.,-180.,180.,'°',5.); self.axes.append(field); form.addRow(label,field)
        self.advanced=QToolButton(self); self.advanced.setText('Stand dimensions'); self.advanced.setCheckable(True)
        self.advanced.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        self.advanced.setArrowType(Qt.ArrowType.RightArrow); layout.addWidget(self.advanced)
        self.dim_panel=QWidget(); dl=QVBoxLayout(self.dim_panel); dl.setContentsMargins(0,0,0,0); df=_form(dl)
        self.dims=[]
        for label in ('Base width','Base depth','Post width','Contact pad width'):
            field=SpinField(0.,0.,1e7); field.setSpecialValueText('Automatic')
            self.dims.append(field); df.addRow(label,field)
        layout.addWidget(self.dim_panel); self.dim_panel.hide()
        self.advanced.toggled.connect(self._show_dimensions)
        self.include=_check('Paint mounting surface')
        self.include.setToolTip('Include this patch in future painting eligibility. Does not override fixture obstruction or validation.')
        layout.addWidget(self.include)
        for control in (self.side,self.stand): control.currentIndexChanged.connect(self._changed)
        for control in (self.height,*self.axes,*self.dims):
            control.spin.valueChanged.connect(self._changed)
            control.spin.lineEdit().textEdited.connect(self._changed)
        self.include.toggled.connect(self._changed)

    def _changed(self,*args):
        if not self._loading: self.changed.emit()

    def _show_dimensions(self,shown):
        self.dim_panel.setVisible(shown)
        self.advanced.setArrowType(Qt.ArrowType.DownArrow if shown else Qt.ArrowType.RightArrow)

    def load(self,spec,count):
        self._loading=True
        self.side.clear(); self.side.addItems(self.SIDES); self.seed=None
        if spec.seed is not None and count==1: self.set_pick(spec.seed)
        else: self.side.setCurrentText(spec.side if spec.side in self.SIDES else 'Automatic')
        self.stand.setCurrentText(spec.stand); self.height.setValue(spec.height)
        for field,value in zip(self.axes,spec.angles): field.setValue(value)
        for field,value in zip(self.dims,(spec.base_width,spec.base_depth,spec.post_width,spec.pad_width)): field.setValue(value)
        self.include.setChecked(spec.include_face)
        self.advanced.setChecked(any(x>0 for x in (spec.base_width,spec.base_depth,spec.post_width,spec.pad_width)))
        self._loading=False

    def set_pick(self,seed):
        while self.side.count()>len(self.SIDES): self.side.removeItem(self.side.count()-1)
        self.seed=int(seed); self.side.addItem(f'Picked triangle {self.seed}'); self.side.setCurrentIndex(self.side.count()-1)

    def spec(self):
        seed=self.seed if self.side.currentIndex()>=len(self.SIDES) else None
        return MountSpec('Manual' if seed is not None else self.side.currentText(),self.height.value(),
                         tuple(w.value() for w in self.axes),self.stand.currentText(),
                         *(w.value() for w in self.dims),self.include.isChecked(),seed)


class FactorySetupPanel(QWidget):
    """Fixed right-side setup. Apply commits each stage; Reset discards its draft.

    No modal Arrange -> Mount -> Arrange loop. The viewport remains visible.
    Lock & Validate first freezes ALL physical groups (including hidden ones),
    then starts the existing revision-checked, cancellable review worker.
    """
    def __init__(self,controller,style,parent=None):
        super().__init__(parent); self.controller=controller; self.workspace=controller.workspace
        self._arrange_key=None; self._mount_key=None
        self._arrange_dirty=False; self._mount_dirty=False; self._resetting=False
        self.setObjectName('FactorySetupPanel'); self.setFixedWidth(346)
        self.setStyleSheet(style+'#FactorySetupPanel{border-left:1px solid #b0b0b0;}')
        layout=QVBoxLayout(self); layout.setContentsMargins(8,6,8,6); layout.setSpacing(6)
        header=QHBoxLayout(); heading=QLabel('Factory Setup'); heading.setStyleSheet('font-weight:700;'); header.addWidget(heading,1)
        close=QToolButton(self); self.close_button=close; close.setText('×'); close.setToolTip('Close setup panel (keeps applied settings)'); close.setAccessibleName('Close Factory Setup')
        close.clicked.connect(lambda _=False:controller.set_setup_visible(False)); header.addWidget(close); layout.addLayout(header)
        self.lock_banner=QWidget(); lock_row=QHBoxLayout(self.lock_banner); lock_row.setContentsMargins(0,0,0,0)
        lock_row.addWidget(_note('Positions locked'),1); self.unlock=QPushButton('Unlock'); self.unlock.clicked.connect(self._unlock); lock_row.addWidget(self.unlock)
        layout.addWidget(self.lock_banner); self.lock_banner.hide()
        self.tabs=QTabWidget(self); layout.addWidget(self.tabs,1)
        self._build_arrange(); self._build_mount(); self._build_review()
        self.message=_note(); self.message.setStyleSheet('color:#9a3412;'); layout.addWidget(self.message); self.message.hide()
        self.message_details=QPushButton('Show Details'); self.message_details.clicked.connect(self._show_error_details)
        layout.addWidget(self.message_details); self.message_details.hide(); self._error_details=''
        self.operation_row=QWidget(); operation=QHBoxLayout(self.operation_row); operation.setContentsMargins(0,0,0,0)
        self.operation_status=_note(); operation.addWidget(self.operation_status,1)
        self.cancel_operation=QPushButton('Cancel'); self.cancel_operation.clicked.connect(controller.cancel_setup_operation)
        operation.addWidget(self.cancel_operation); layout.addWidget(self.operation_row); self.operation_row.hide()
        self.tabs.currentChanged.connect(lambda _:self._show_message(''))
        self.sync()

    def _page(self,title):
        scroll=QScrollArea(); scroll.setWidgetResizable(True); scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        content=QWidget(); layout=QVBoxLayout(content); layout.setContentsMargins(5,7,5,5); layout.setSpacing(8)
        scroll.setWidget(content); self.tabs.addTab(scroll,title); return layout

    def _buttons(self,layout,reset,apply,next_action,next_label):
        row=QHBoxLayout(); row.setSpacing(4)
        reset_button=QPushButton('Reset'); reset_button.clicked.connect(reset); row.addWidget(reset_button)
        apply_button=QPushButton('Apply'); apply_button.clicked.connect(apply); row.addWidget(apply_button)
        next_button=QPushButton(next_label); next_button.clicked.connect(next_action); row.addWidget(next_button)
        layout.addLayout(row); return reset_button,apply_button,next_button

    def _build_arrange(self):
        layout=self._page('Arrange')
        layout.addWidget(_note('Arrange workpieces in rows and columns.'))
        self.arrange_fields=QWidget(); vl=QVBoxLayout(self.arrange_fields); vl.setContentsMargins(0,0,0,0); f=_form(vl)
        self.arrangement=QComboBox(); self.arrangement.addItems(['Automatic','Manual columns']); f.addRow('Arrangement',self.arrangement)
        self.columns=SpinField(2,1,2,'',1,integer=True); self.columns_label=QLabel('Columns'); f.addRow(self.columns_label,self.columns)
        self.gx=SpinField(300.,0.,1e7); self.gy=SpinField(300.,0.,1e7)
        f.addRow('Column gap (X)',self.gx); f.addRow('Row gap (Y)',self.gy)
        self.gx.setToolTip('Minimum gap between combined workpiece and stand envelopes along X.')
        self.gy.setToolTip('Minimum gap between combined workpiece and stand envelopes along Y.')
        self.arrangement.currentIndexChanged.connect(self._columns_visible)
        self.arrangement.currentIndexChanged.connect(self._arrange_changed)
        for field in (self.columns,self.gx,self.gy):
            field.spin.valueChanged.connect(self._arrange_changed)
            field.spin.lineEdit().textEdited.connect(self._arrange_changed)
        layout.addWidget(self.arrange_fields)
        self.grid_summary=_note(); layout.addWidget(self.grid_summary)
        self.arrange_draft=_note(); layout.addWidget(self.arrange_draft)
        self.units_note=_note('Source units are selected when importing models.'); layout.addWidget(self.units_note)
        layout.addStretch(1)
        self.arrange_reset,self.arrange_apply,self.arrange_next=self._buttons(layout,self._reset_arrange,lambda _=False:self._apply_arrange(),lambda _=False:self._apply_arrange(True),'Mount ›')

    def _columns_visible(self,_=None):
        visible=self.arrangement.currentIndex()==1; self.columns.setVisible(visible); self.columns_label.setVisible(visible)

    def _build_mount(self):
        layout=self._page('Mount')
        self.selected=_note(); layout.addWidget(self.selected)
        row=QHBoxLayout(); self.select_all=QPushButton('Select all'); self.select_all.setToolTip('Select all loaded workpieces, including hidden ones.'); self.select_all.clicked.connect(self._select_all); row.addWidget(self.select_all)
        self.remove=QPushButton('Remove Stand'); self.remove.clicked.connect(self._remove_mount); row.addWidget(self.remove); layout.addLayout(row)
        self.mount_editor=MountEditor(); layout.addWidget(self.mount_editor)
        self.mount_draft=_note(); layout.addWidget(self.mount_draft)
        self.mount_editor.changed.connect(self._mount_changed)
        layout.addStretch(1)
        self.mount_reset,self.mount_apply,self.mount_next=self._buttons(layout,self._reset_mount,lambda _=False:self._apply_mount(),lambda _=False:self._apply_mount(True),'Review ›')
        self.skip_mount=QPushButton('Go to Review'); self.skip_mount.setToolTip('Review the currently applied geometry without changing mounting settings.')
        self.skip_mount.clicked.connect(lambda _=False:self.tabs.setCurrentIndex(2)); layout.addWidget(self.skip_mount)

    def _build_review(self):
        layout=self._page('Review'); self.review_summary=_note(); layout.addWidget(self.review_summary)
        self.review_status=QLabel('NOT_CHECKED'); self.review_status.setStyleSheet('font-weight:700;font-size:14px;'); layout.addWidget(self.review_status)
        self.review_details=_note(); layout.addWidget(self.review_details)
        layout.addWidget(_note('Locking includes hidden workpieces. Unlock before changing the arrangement or mounting.'))
        layout.addWidget(_note('Geometric review only. No fixture load, stability, coating, reachability or robot safety certification.'))
        self.review_button=QPushButton('Lock & Validate'); self.review_button.clicked.connect(self._review); layout.addWidget(self.review_button)
        self.details_button=QPushButton('Show Details'); self.details_button.clicked.connect(self.controller.show_validation_report); layout.addWidget(self.details_button)
        layout.addStretch(1)

    def _show_message(self,message,details=''):
        self.message.setText(message); self.message.setVisible(bool(message))
        self._error_details=details; self.message_details.setVisible(bool(details))

    def _show_error_details(self):
        if not self._error_details: return
        box=QMessageBox(self); box.setWindowTitle('Factory mounting'); box.setText('Mounting details')
        box.setDetailedText(self._error_details); box.exec()

    def _perform(self,action):
        self._show_message('')
        if self.controller.busy: return False
        try: action()
        except Exception as exc:
            self._show_message(str(exc)); return False
        return True

    def _arrange_changed(self,*args):
        if not self._resetting:
            self._arrange_dirty=True; self.arrange_draft.setText('Unapplied arrangement changes')

    def _mount_changed(self,*args):
        self._mount_dirty=True; self.mount_draft.setText('Unapplied mounting changes')

    def _reset_arrange(self):
        self._resetting=True
        cfg=self.workspace.layout_config; count=len(self.workspace.ordered_models())
        self.arrangement.setCurrentIndex(0 if cfg.columns==0 else 1)
        self.columns.setRange(1,max(count,1)); self.columns.setValue(min(cfg.columns or 2,max(count,1)))
        self.gx.setValue(cfg.gap_x if cfg.gap_x is not None else 300.)
        self.gy.setValue(cfg.gap_y if cfg.gap_y is not None else 300.)
        self._columns_visible(); self._show_message('')
        self._resetting=False; self._arrange_dirty=False; self.arrange_draft.clear()

    def _apply_arrange(self,next_stage=False):
        w=self.workspace
        if w.layout_locked or not w.layout_config.confirmed_mm: return
        cfg=replace(w.layout_config,columns=0 if self.arrangement.currentIndex()==0 else self.columns.value(),
                    gap_x=self.gx.value(),gap_y=self.gy.value(),aspect=1.)
        was_dirty=self._arrange_dirty; self._arrange_dirty=False
        if self._perform(lambda:self.controller.apply_arrangement(cfg)):
            self._arrange_dirty=False; self.arrange_draft.clear()
            if next_stage: self.tabs.setCurrentIndex(1)
        else: self._arrange_dirty=was_dirty

    def _reset_mount(self):
        w=self.workspace; m=w.active
        current=m.fixture.spec if m is not None and m.fixture is not None else MountSpec()
        self.mount_editor.load(current,len(w.selected_ids)); self._show_message('')
        self._mount_dirty=False; self.mount_draft.clear()

    def _select_all(self):
        w=self.workspace; w.select([m.model_id for m in w.ordered_models()],w.active_id); self.controller.refresh()

    def _apply_mount(self,next_stage=False):
        w=self.workspace
        if w.layout_locked or not w.selected_ids or not w.layout_config.confirmed_mm: return
        spec=self.mount_editor.spec()
        # Keep the draft until the provisional worker result has committed.
        self._perform(lambda:self.controller.apply_mount(spec,next_stage))

    def mount_completed(self,success,next_stage,error=None):
        if success:
            self._reset_mount()
            if next_stage: self.tabs.setCurrentIndex(2)
            self._show_message('Mounting preview applied. Lock & Validate to check geometry.')
        else:
            self._mount_dirty=True; self.mount_draft.setText('Unapplied mounting changes')
            self._show_message('Mounting cancelled; previous configuration retained.' if error and error.startswith('Mounting cancelled') else 'Mounting could not be applied. Previous configuration retained.', '' if error and error.startswith('Mounting cancelled') else error or 'No mounting result.')

    def _remove_mount(self):
        if self._perform(lambda:self.controller.apply_mount('remove')): self._reset_mount()

    def _unlock(self):
        self._perform(lambda:self.controller.apply_arrangement(self.workspace.layout_config,False))

    def _review(self):
        w=self.workspace
        if self._arrange_dirty or self._mount_dirty:
            self.tabs.setCurrentIndex(0 if self._arrange_dirty else 1)
            self._show_message('Apply or Reset the pending edits before locking and validating.'); return
        if not w.layout_config.confirmed_mm: self._show_message('Import workpieces with confirmed units.'); return
        if not w.layout_locked and not self._perform(lambda:self.controller.apply_arrangement(w.layout_config,True)): return
        self._perform(self.controller.start_validation)

    def open_stage(self,index=None,seed=None):
        self.sync(); self._show_message('')
        if index is not None: self.tabs.setCurrentIndex(index)
        if seed is not None and len(self.workspace.selected_ids)==1: self.mount_editor.set_pick(seed)

    def sync(self):
        w=self.workspace; models=w.ordered_models(); n=len(models); m=w.active; ids=w.selected_ids
        cfg=w.layout_config; locked=w.layout_locked; ready=n>0 and cfg.confirmed_mm and not self.controller.busy
        self.tabs.setEnabled(not self.controller.busy)
        job=self.controller.mount_worker or self.controller.validation_worker
        self.close_button.setEnabled(not self.controller.busy)
        self.operation_row.setVisible(job is not None)
        if job is not None:
            stopping=job.isInterruptionRequested()
            self.operation_status.setText('Cancelling…' if stopping else 'Calculating mounting…' if self.controller.mount_worker is not None else 'Checking geometry…')
            self.cancel_operation.setEnabled(not stopping)
        arrange_key=(cfg,n)
        if arrange_key!=self._arrange_key:
            had_draft=self._arrange_dirty
            self._arrange_key=arrange_key; self._reset_arrange()
            if had_draft: self._show_message('Layout changed; unapplied arrangement edits were reset.')
        mount_key=(w.active_id,tuple((x.model_id,x.fixture.spec if x.fixture is not None else None) for x in models if x.model_id in ids))
        if mount_key!=self._mount_key:
            had_draft=self._mount_dirty
            self._mount_key=mount_key; self._reset_mount()
            if had_draft: self._show_message('Selection or applied mount changed; mounting draft was reset.')
        editable=ready and not locked
        self.lock_banner.setVisible(locked); self.unlock.setEnabled(locked and not self.controller.busy)
        self.arrange_fields.setEnabled(editable)
        for b in (self.arrange_reset,self.arrange_apply,self.arrange_next): b.setEnabled(editable)
        self.units_note.setVisible(not cfg.confirmed_mm)
        plan=w.layout_plan
        self.grid_summary.setText(f'{plan.rows} rows × {plan.columns} columns' if plan is not None else 'No visible workpieces arranged')
        selected=[x for x in models if x.model_id in ids]; mounted=sum(x.fixture is not None for x in selected)
        label=f'{len(selected)} selected · {mounted} mounted'
        if len(selected)>1 and len({x.fixture.spec if x.fixture else None for x in selected})>1: label+='\nMixed settings — Apply replaces selected mounts.'
        if not selected: label='Select workpieces in the manager or viewport.'
        self.selected.setText(label)
        can_mount=editable and bool(ids) and m is not None
        self.mount_editor.setEnabled(can_mount); self.select_all.setEnabled(editable and n>0)
        self.remove.setEnabled(can_mount and mounted>0)
        for b in (self.mount_reset,self.mount_apply,self.mount_next): b.setEnabled(can_mount)
        self.skip_mount.setEnabled(n>0 and not self.controller.busy)
        total_mounted=sum(x.fixture is not None for x in models)
        self.review_summary.setText(f'{n} workpieces · {total_mounted} mounted\n'+('Positions locked' if locked else 'Editable preview'))
        report=w.layout_report; self.review_status.setText(report.status.value)
        invalid=sum(f.status==Status.INVALID for f in report.findings)
        uncertain=sum(f.status==Status.UNCERTAIN for f in report.findings)
        if report.status==Status.INVALID:
            review_text=f'{invalid} invalid, {uncertain} uncertain. Unlock and correct mounting or layout.'
        elif report.status==Status.UNCERTAIN:
            review_text=f'{uncertain} unresolved finding(s). Review details; layout is not verified.'
        elif report.status==Status.VALID:
            review_text='No geometric findings in this review.'
        else:
            review_text='Run geometric validation to check the preview.'
        eligible,reason=getattr(self.controller,"generation_eligibility",w.preview_eligibility)()
        if report.status in (Status.VALID,Status.UNCERTAIN,Status.INVALID):
            review_text+='\n'+reason+' Path generation is not implemented in C1.'
        self.review_details.setText(review_text)
        self.review_button.setText('Validate again' if locked else 'Lock & Validate'); self.review_button.setEnabled(ready)
        self.details_button.setEnabled(bool(models) and not self.controller.busy)


def individual_path_dialog(parent,workspace,style):
    """Explicit shared edit of the selected instances; other models unaffected."""
    active=workspace.active; selected=[m for m in workspace.ordered_models() if m.model_id in workspace.selected_ids]
    if active is None or not selected: return None
    dialog=QDialog(parent); dialog.setWindowTitle('Workpiece Path Settings'); dialog.setStyleSheet(style)
    layout=QVBoxLayout(dialog); layout.addWidget(_note(active.name if len(selected)==1 else f'{len(selected)} selected workpieces'))
    if len(selected)>1: layout.addWidget(_note('Apply the same settings to all selected workpieces.'))
    inheritance=QComboBox(); inheritance.addItems(['Use global settings','Use individual settings'])
    inheritance.setCurrentIndex(1 if any(m.individual_path for m in selected) else 0)
    form=_form(layout); form.addRow('Settings',inheritance)
    settings=active.settings
    mode=QComboBox(); mode.addItems(['Adaptive','Conform','Mesh Flow']); mode.setCurrentText(settings.mode); form.addRow('Path mode',mode)
    pitch=SpinField(settings.pitch_mm,.1,1e7); form.addRow('Pitch',pitch)
    standoff=SpinField(settings.standoff_mm,0.,1e7); form.addRow('Standoff',standoff)
    def state():
        individual=inheritance.currentIndex()==1
        for control in (mode,pitch,standoff): control.setEnabled(individual)
    inheritance.currentIndexChanged.connect(lambda _:state()); state()
    buttons=QDialogButtonBox(QDialogButtonBox.StandardButton.Ok|QDialogButtonBox.StandardButton.Cancel)
    buttons.button(QDialogButtonBox.StandardButton.Ok).setText('Apply')
    buttons.accepted.connect(dialog.accept); buttons.rejected.connect(dialog.reject); layout.addWidget(buttons)
    if dialog.exec()!=QDialog.DialogCode.Accepted: return None
    return inheritance.currentIndex()==1,dict(mode=mode.currentText(),pitch_mm=pitch.value(),standoff_mm=standoff.value())


class ValidationWorker(QThread):
    result=Signal(object)
    progress=Signal(str)
    def __init__(self, models, config, locked, revision, parent=None):
        super().__init__(parent); self.models=tuple(replace(m,transform=m.transform.copy(),settings=replace(m.settings),regions=set(m.regions)) for m in models); self.config=config; self.locked=locked; self.revision=revision
    def run(self):
        try:
            report=validate_layout(self.models,self.config,self.locked,self.revision,self.isInterruptionRequested,self.progress.emit)
            if not self.isInterruptionRequested(): self.result.emit(report)
        except InterruptedError:
            pass
        except Exception as exc:
            self.result.emit(Report(Status.UNCERTAIN,(Finding(Status.UNCERTAIN,'',str(exc),'GEO-002'),),self.revision))


class MountWorker(QThread):
    result=Signal(object)
    failed=Signal(str)

    def __init__(self,models,ids,spec,config,revision,parent=None):
        super().__init__(parent)
        # Geometry is immutable and never rendered or edited by the worker.
        self.models=tuple(replace(m,transform=m.transform.copy(),settings=replace(m.settings),regions=set(m.regions)) for m in models)
        self.ids=tuple(ids); self.spec=spec; self.config=config; self.revision=revision

    def run(self):
        from .mount_search import prepare_preview_mounts
        try:
            result=prepare_preview_mounts(self.models,self.ids,self.spec,self.config,self.isInterruptionRequested)
            if not self.isInterruptionRequested(): self.result.emit(result)
        except InterruptedError:
            pass
        except Exception as exc:
            if not self.isInterruptionRequested(): self.failed.emit(str(exc))
