from .c2_snapshots import copy_models

"""Integrated non-modal Factory setup, individual settings and review worker."""
from dataclasses import replace

from PySide6.QtCore import QSize, Qt, QThread, Signal
from PySide6.QtWidgets import (
    QAbstractSpinBox,
    QCheckBox,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFormLayout,
    QFrame,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSpinBox,
    QTabWidget,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from app.ui.ribbon import _BTN_CSS, _CHK_CSS, _SPIN_CSS

from .c21_sidebars import light_panel
from .layout import LayoutConfig
from .mounting import MountSpec
from .validation import Finding, Report, Status, validate_layout


class _FocusedDoubleSpinBox(QDoubleSpinBox):
    def wheelEvent(self, event):
        if not self.hasFocus():
            event.ignore()
            return
        super().wheelEvent(event)


class SpinField(QWidget):
    """Reuse Phase A5.1 dark-grey arrow icons; native keyboard/wheel editing stays."""
    def __init__(self,value,lo,hi,suffix=' mm',step=10.,integer=False,parent=None,focused_wheel=False):
        super().__init__(parent)
        from .controller import _quantity_arrow_icon
        row=QHBoxLayout(self); row.setContentsMargins(0,0,0,0); row.setSpacing(1)
        self.spin=QSpinBox() if integer else (_FocusedDoubleSpinBox() if focused_wheel else QDoubleSpinBox())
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
            field=SpinField(0.,-180.,180.,'°',5.,parent=self);self.axes.append(field)
            # Preserve existing stored mounting yaw, but planar assembly rotation
            # is now mouse-only. Roll and pitch still define contact inclination.
            if label=='Yaw Z':field.hide()
            else:form.addRow(label,field)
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
        self.include.stateChanged.connect(lambda _=None:self._changed('include_face'))
        # User edits are tracked per field. A mixed selection never silently
        # adopts the active workpiece's settings.
        self._edited=set()
        self.side.currentIndexChanged.disconnect(self._changed)
        self.stand.currentIndexChanged.disconnect(self._changed)
        self.side.currentIndexChanged.connect(lambda _=None:self._changed('side'))
        self.stand.currentIndexChanged.connect(lambda _=None:self._changed('stand'))
        for field,key in [(self.height,'height'),
                          *[(f,f'angle_{i}') for i,f in enumerate(self.axes)],
                          *[(f,name) for f,name in zip(self.dims,('base_width','base_depth','post_width','pad_width'))]]:
            field.spin.valueChanged.disconnect(self._changed)
            field.spin.lineEdit().textEdited.disconnect(self._changed)
            field.spin.valueChanged.connect(lambda _=None,k=key:self._changed(k))
            field.spin.lineEdit().textEdited.connect(lambda _=None,k=key:self._changed(k))

    def _changed(self,key=None):
        if not self._loading:
            if key is not None: self._edited.add(key)
            self.changed.emit()

    @staticmethod
    def _source_spec(model):
        return model.fixture.spec if model.fixture is not None else MountSpec()

    def load_selection(self, models):
        """Display mixed values, preserving all untouched per-model values."""
        models=tuple(models)
        base=self._source_spec(models[0]) if models else MountSpec()
        self.load(base,len(models))
        if len(models)<2: return
        specs=[self._source_spec(m) for m in models]
        self._loading=True
        try:
            for combo,key in ((self.side,'side'),(self.stand,'stand')):
                if len({getattr(spec,key) for spec in specs})>1:
                    combo.addItem('Mixed')
                    combo.setCurrentIndex(combo.count()-1)
                    combo.model().item(combo.currentIndex()).setEnabled(False)
            fields=[(self.height,'height'),
                    *[(f,f'angle_{i}') for i,f in enumerate(self.axes)],
                    *[(f,k) for f,k in zip(self.dims,('base_width','base_depth','post_width','pad_width'))]]
            for field,key in fields:
                def value(spec, key=key):
                    return spec.angles[int(key[-1])] if key.startswith('angle_') else getattr(spec,key)
                if len({value(spec) for spec in specs})>1:
                    spin=field.spin
                    # A sentinel below the valid range is presentation only.
                    sentinel=-10000001.
                    spin.setMinimum(sentinel)
                    spin.setSpecialValueText('Mixed')
                    spin.setValue(sentinel)
            if len({spec.include_face for spec in specs})>1:
                self.include.setTristate(True)
                self.include.setCheckState(Qt.CheckState.PartiallyChecked)
        finally:
            self._loading=False
            self._edited.clear()

    def specs_for(self,models):
        """Return individual specifications with only explicitly edited fields."""
        models=tuple(models)
        if not models: raise ValueError('No selected workpieces')
        edited=set(self._edited)
        if len(models)==1:
            return {models[0].model_id:self.spec()}
        updates={}
        for key in edited:
            if key=='side':
                side=self.side.currentText()
                if side not in self.SIDES: raise ValueError('Select a mounting face')
                updates.update(side=side,seed=None)
            elif key=='stand':
                stand=self.stand.currentText()
                if stand not in ('Pedestal','Dual post','Frame'): raise ValueError('Select a stand')
                updates['stand']=stand
            elif key=='include_face':
                if self.include.checkState()==Qt.CheckState.PartiallyChecked:
                    raise ValueError('Choose a mounting-surface setting')
                updates[key]=self.include.isChecked()
            elif key.startswith('angle_'):
                continue
            else:
                field={'height':self.height,**dict(zip(('base_width','base_depth','post_width','pad_width'),self.dims))}[key]
                if field.value()<=-10000000.:
                    raise ValueError(f'Choose a value for {key}')
                updates[key]=field.value()
        results={}
        for model in models:
            source=self._source_spec(model)
            spec=replace(source,**updates)
            if any(key.startswith('angle_') for key in edited):
                a=list(source.angles)
                for i,field in enumerate(self.axes):
                    if f'angle_{i}' in edited:
                        if field.value()<=-10000000.: raise ValueError('Choose an angle')
                        a[i]=field.value()
                spec=replace(spec,angles=tuple(a))
            results[model.model_id]=spec
        return results

    def _show_dimensions(self,shown):
        self.dim_panel.setVisible(shown)
        self.advanced.setArrowType(Qt.ArrowType.DownArrow if shown else Qt.ArrowType.RightArrow)

    def load(self,spec,count):
        self._loading=True
        self._edited.clear()
        for field,minimum in [(self.height,1.),*[(f,-180.) for f in self.axes],*[(f,0.) for f in self.dims]]:
            field.spin.setSpecialValueText('Automatic' if field in self.dims else '')
            field.spin.setMinimum(minimum)
        self.include.setTristate(False)
        for combo in (self.side,self.stand):
            idx=combo.findText('Mixed')
            if idx>=0: combo.removeItem(idx)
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
    """Fixed right-side setup. Arrange commits edits immediately; mounting is explicit.

    No modal Arrange -> Mount -> Arrange loop. The viewport remains visible.
    Lock & Validate first freezes ALL physical groups (including hidden ones),
    then starts the existing revision-checked, cancellable review worker.
    """
    def __init__(self,controller,style,parent=None):
        super().__init__(parent); self.controller=controller; self.workspace=controller.workspace
        self._arrange_key=None; self._mount_key=None
        self._arrange_dirty=False; self._mount_dirty=False; self._resetting=False
        self.setObjectName('FactorySetupPanel'); self.setMinimumWidth(0)
        self.setStyleSheet(style+'#FactorySetupPanel{background:#f0f0f0;border-left:1px solid #b0b0b0;}'
                           'QTabWidget#FactorySetupTabs::pane{background:#f0f0f0;border:1px solid #c8c8c8;}'
                           'QTabWidget#FactorySetupTabs QTabBar{background:#f0f0f0;}'
                           'QTabWidget#FactorySetupTabs QTabBar::tab{background:#e5e5e5;color:#222;padding:5px 10px;}'
                           'QTabWidget#FactorySetupTabs QTabBar::tab:selected{background:#f0f0f0;}'
                           'QTabWidget#FactorySetupTabs QStackedWidget, QScrollArea#FactorySetupPageScroll, '
                           'QWidget#FactorySetupPageViewport, QWidget#FactorySetupPage{background:#f0f0f0;}')
        light_panel(self)
        layout=QVBoxLayout(self); layout.setContentsMargins(8,6,8,6); layout.setSpacing(6)
        self.lock_banner=QWidget(); lock_row=QHBoxLayout(self.lock_banner); lock_row.setContentsMargins(0,0,0,0)
        lock_row.addWidget(_note('Positions locked'),1); self.unlock=QPushButton('Unlock'); self.unlock.clicked.connect(self._unlock); lock_row.addWidget(self.unlock)
        layout.addWidget(self.lock_banner); self.lock_banner.hide()
        self.tabs=QTabWidget(self);self.tabs.setObjectName('FactorySetupTabs')
        light_panel(self.tabs);light_panel(self.tabs.tabBar());layout.addWidget(self.tabs,1)
        self._build_arrange(); self._build_mount(); self._build_review()
        self.message=_note(); self.message.setStyleSheet('color:#9a3412;background:#f0f0f0;'); layout.addWidget(self.message); self.message.hide()
        self.message_details=QPushButton('Show Details'); self.message_details.clicked.connect(self._show_error_details)
        layout.addWidget(self.message_details); self.message_details.hide(); self._error_details=''
        self.operation_row=QWidget(); operation=QHBoxLayout(self.operation_row); operation.setContentsMargins(0,0,0,0)
        self.operation_status=_note(); operation.addWidget(self.operation_status,1)
        self.cancel_operation=QPushButton('Cancel'); self.cancel_operation.clicked.connect(controller.cancel_setup_operation)
        operation.addWidget(self.cancel_operation); layout.addWidget(self.operation_row); self.operation_row.hide()
        self.tabs.currentChanged.connect(lambda _:self._show_message(''))
        self.sync()

    def _page(self,title):
        scroll=QScrollArea(); scroll.setObjectName('FactorySetupPageScroll'); scroll.setWidgetResizable(True); scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.viewport().setObjectName('FactorySetupPageViewport')
        light_panel(scroll);light_panel(scroll.viewport())
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        content=QWidget(); content.setObjectName('FactorySetupPage');light_panel(content)
        layout=QVBoxLayout(content); layout.setContentsMargins(5,7,5,5); layout.setSpacing(8)
        scroll.setWidget(content); self.tabs.addTab(scroll,title); return layout

    def _buttons(self,layout,reset,action,label):
        row=QHBoxLayout(); row.setSpacing(4)
        reset_button=QPushButton('Reset'); reset_button.clicked.connect(reset); row.addWidget(reset_button)
        action_button=QPushButton(label); action_button.clicked.connect(action); row.addWidget(action_button)
        layout.addLayout(row); return reset_button,action_button

    def _build_arrange(self):
        layout=self._page('Arrange')
        layout.addWidget(_note('Arrange workpieces on the floor.'))
        self.arrange_fields=QWidget(); vl=QVBoxLayout(self.arrange_fields); vl.setContentsMargins(0,0,0,0); f=_form(vl)
        self.arrangement=QComboBox(); self.arrangement.addItems(['Automatic','Custom']); self.arrangement.setToolTip('Custom: arrange in columns, then drag bodies on the floor grid or rotate by 45°.'); f.addRow('Arrangement',self.arrangement)
        self.columns=SpinField(2,1,2,'',1,integer=True); self.columns_label=QLabel('Columns'); f.addRow(self.columns_label,self.columns)
        self.gx=SpinField(300.,0.,1e7); self.gy=SpinField(300.,0.,1e7)
        f.addRow('Column gap (X)',self.gx); f.addRow('Row gap (Y)',self.gy)
        self.gx.setToolTip('Minimum gap between combined workpiece and stand envelopes along X.')
        self.gy.setToolTip('Minimum gap between combined workpiece and stand envelopes along Y.')
        self.arrangement.currentIndexChanged.connect(self._columns_visible)
        self.arrangement.currentIndexChanged.connect(self._arrange_changed)
        for field in (self.columns,self.gx,self.gy):
            field.spin.valueChanged.connect(self._arrange_changed)
        layout.addWidget(self.arrange_fields)
        self.grid_summary=_note(); layout.addWidget(self.grid_summary)
        self.arrange_draft=_note('Changes are applied automatically.'); layout.addWidget(self.arrange_draft)
        layout.addStretch(1)
        self.arrange_reset,self.arrange_next=self._buttons(layout,self._restore_arrange_defaults,lambda _=False:self.tabs.setCurrentIndex(1),'Mount ›')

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
        self.mount_reset,self.mount_apply=self._buttons(layout,self._reset_mount,lambda _=False:self._apply_mount(),'Mount Selected')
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
            self._arrange_dirty=True; self._apply_arrange()

    def _mount_changed(self,*args):
        self._mount_dirty=True; self.mount_draft.setText('Settings for next Mount Selected action')

    def _reset_arrange(self):
        self._resetting=True
        cfg=self.workspace.layout_config; count=len(self.workspace.ordered_models())
        self.arrangement.setCurrentIndex(1 if cfg.manual or cfg.columns>0 else 0)
        self.columns.setRange(1,max(count,1)); self.columns.setValue(min(cfg.columns or 2,max(count,1)))
        self.gx.setValue(cfg.gap_x if cfg.gap_x is not None else 300.)
        self.gy.setValue(cfg.gap_y if cfg.gap_y is not None else 300.)
        self._columns_visible(); self._show_message('')
        self._resetting=False; self._arrange_dirty=False
        self.arrange_draft.setText('Changes are applied automatically.')

    def _restore_arrange_defaults(self):
        self._resetting=True
        try:
            self.arrangement.setCurrentIndex(0)
            self.columns.setValue(min(2,self.columns.spin.maximum()))
            self.gx.setValue(300.); self.gy.setValue(300.)
            self._columns_visible()
        finally:self._resetting=False
        self._arrange_dirty=True
        self._apply_arrange()

    def _apply_arrange(self,next_stage=False):
        w=self.workspace
        if self._resetting:return
        if w.layout_locked or not w.layout_config.confirmed_mm or self.controller.busy:
            self._reset_arrange();return
        custom=self.arrangement.currentIndex()==1
        # Interpret completed edits once without reentrant valueChanged signals.
        self._resetting=True
        try:
            cfg=replace(w.layout_config,columns=self.columns.value() if custom else 0,
                        manual=custom,gap_x=self.gx.value(),gap_y=self.gy.value(),aspect=1.)
        finally:self._resetting=False
        self._arrange_dirty=False
        if cfg!=w.layout_config:
            if not self._perform(lambda:self.controller.apply_arrangement(cfg)):
                message=self.message.text();self._reset_arrange();self._show_message(message);return
        self.arrange_draft.setText('Changes are applied automatically.')
        if next_stage:self.tabs.setCurrentIndex(1)

    def _reset_mount(self):
        w=self.workspace; m=w.active
        models=[x for x in w.ordered_models() if x.model_id in w.selected_ids]
        self.mount_editor.load_selection(models); self._show_message('')
        self._mount_dirty=False; self.mount_draft.clear()

    def _select_all(self):
        w=self.workspace; w.select([m.model_id for m in w.ordered_models()],w.active_id); self.controller.refresh()

    def _apply_mount(self,next_stage=False):
        w=self.workspace
        if w.layout_locked or not w.selected_ids or not w.layout_config.confirmed_mm: return
        selected=[m for m in w.ordered_models() if m.model_id in w.selected_ids]
        specs=self.mount_editor.specs_for(selected)
        # An unchanged selection of already-mounted models must not remount
        # those workpieces simply because the user opened the settings panel.
        targets=selected
        if len(selected)>1 and not self.mount_editor._edited:
            targets=[m for m in selected if m.fixture is None]
            if not targets:
                self._show_message('No mounting settings changed; existing mountings retained.')
                if next_stage:self.tabs.setCurrentIndex(2)
                return
        targets_specs={m.model_id:specs[m.model_id] for m in targets}
        spec=next(iter(targets_specs.values())) if len(targets_specs)==1 else targets_specs
        self._perform(lambda:self.controller.apply_mount(spec,next_stage,target_ids=[m.model_id for m in targets]))

    def mount_completed(self,success,next_stage,error=None):
        if success:
            self._reset_mount()
            if next_stage: self.tabs.setCurrentIndex(2)
            self._show_message('Mounting preview applied. Lock & Validate to check geometry.')
        else:
            self._mount_dirty=True; self.mount_draft.setText('Settings for next Mount Selected action')
            self._show_message('Mounting cancelled; previous configuration retained.' if error and error.startswith('Mounting cancelled') else 'Mounting could not be applied. Previous configuration retained.', '' if error and error.startswith('Mounting cancelled') else error or 'No mounting result.')

    def _remove_mount(self):
        if self._perform(lambda:self.controller.apply_mount('remove')): self._reset_mount()

    def _unlock(self):
        self._perform(lambda:self.controller.apply_arrangement(self.workspace.layout_config,False))

    def _review(self):
        w=self.workspace
        if not w.layout_config.confirmed_mm:
            self._show_message('Import normalized geometry before reviewing.'); return
        if not w.layout_locked:
            # Lock & Validate freezes the current positions; it is not a safety override.
            if not self._perform(lambda:self.controller.apply_arrangement(w.layout_config,True,force_positions=True)): return
        # Existing revision-checked geometric review stays authoritative.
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
        self.operation_row.setVisible(job is not None)
        if job is not None:
            stopping=job.isInterruptionRequested()
            self.operation_status.setText('Cancelling…' if stopping else 'Calculating mounting…' if self.controller.mount_worker is not None else 'Checking geometry…')
            self.cancel_operation.setEnabled(not stopping)
        arrange_key=(cfg,n)
        if arrange_key!=self._arrange_key:
            self._arrange_key=arrange_key; self._reset_arrange()
        mount_key=(w.active_id,tuple((x.model_id,x.fixture.spec if x.fixture is not None else None) for x in models if x.model_id in ids))
        if mount_key!=self._mount_key:
            had_draft=self._mount_dirty
            self._mount_key=mount_key; self._reset_mount()
            if had_draft: self._show_message('Selection or applied mount changed; mounting draft was reset.')
        editable=ready and not locked
        self.lock_banner.setVisible(locked); self.unlock.setEnabled(locked and not self.controller.busy)
        self.arrange_fields.setEnabled(editable)
        self.arrange_reset.setEnabled(editable)
        self.arrange_next.setEnabled(n>0 and not self.controller.busy)
        plan=w.layout_plan
        grid_text='Custom · drag workpieces on floor grid' if cfg.manual else (f'{plan.rows} rows × {plan.columns} columns' if plan is not None else ('Automatic · positions retained' if any(x.visible for x in models) else 'No visible workpieces arranged'))
        if cfg.floor_x is not None and plan is None and models:
            from .manual_layout import layout_problems
            if layout_problems(models,cfg):grid_text+='\nFloor or spacing conflict — adjust arrangement or floor before locking.'
        self.grid_summary.setText(grid_text)
        selected=[x for x in models if x.model_id in ids]; mounted=sum(x.fixture is not None for x in selected)
        label=f'{len(selected)} selected · {mounted} mounted'
        if len(selected)>1 and len({x.fixture.spec if x.fixture else None for x in selected})>1: label+='\nMixed settings — unchanged values are preserved per workpiece.'
        if not selected: label='Select workpieces in the manager or viewport.'
        self.selected.setText(label)
        can_mount=editable and bool(ids) and m is not None
        self.mount_editor.setEnabled(can_mount); self.select_all.setEnabled(editable and n>0)
        self.remove.setEnabled(can_mount and mounted>0)
        for b in (self.mount_reset,self.mount_apply): b.setEnabled(can_mount)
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
            review_text+='\n'+reason+' C2 paths are geometric previews only.'
        self.review_details.setText(review_text)
        eligible,reasons=getattr(w,'lock_readiness',lambda:(True,()))()
        self.review_button.setText('Validate again' if locked else 'Lock & Validate')
        self.review_button.setEnabled(ready)
        if not locked and not eligible:
            review_text+='\nLock readiness: '+str(len(reasons))+' issue(s). Positions can be locked for review; generation remains restricted.'
            self.review_details.setText(review_text)
        self.details_button.setEnabled(bool(models) and not self.controller.busy)


def individual_path_dialog(parent,workspace,style,apply=None):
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
    def values(): return inheritance.currentIndex()==1,dict(mode=mode.currentText(),pitch_mm=pitch.value(),standoff_mm=standoff.value())
    def accept_path():
        pitch.spin.interpretText(); standoff.spin.interpretText()
        try:
            if apply is not None: apply(*values())
        except ValueError as exc:
            QMessageBox.warning(dialog,'Path settings not applied',str(exc)); return
        dialog.accept()
    buttons.accepted.connect(accept_path); buttons.rejected.connect(dialog.reject); layout.addWidget(buttons)
    if dialog.exec()!=QDialog.DialogCode.Accepted: return None
    return values()


class ValidationWorker(QThread):
    result=Signal(object)
    progress=Signal(str)
    def __init__(self, models, config, locked, revision, parent=None):
        super().__init__(parent); self.models=copy_models(models); self.config=config; self.locked=locked; self.revision=revision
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
        self.models=copy_models(models)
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
