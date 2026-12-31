"""Factory ribbon, import dialog and GUI-thread workspace controller."""
from dataclasses import replace
from pathlib import Path
from weakref import WeakValueDictionary

from PySide6.QtCore import QEvent, QObject, QPoint, QSettings, QSignalBlocker, QSize, Qt
from PySide6.QtGui import QAction, QColor, QIcon, QPainter, QPixmap, QPolygon
from PySide6.QtWidgets import (
    QAbstractItemView,
    QAbstractSpinBox,
    QApplication,
    QCheckBox,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QMenu,
    QMessageBox,
    QProgressDialog,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QToolButton,
    QVBoxLayout,
    QWidget,
)
from shiboken6 import isValid

from app.ui.ribbon import (
    _BTN_CSS,
    _CHK_CSS,
    _COMBO_CSS,
    _SPIN_CSS,
    RIBBON_H,
    _Group,
    _large_btn,
    _make_icon,
    _row_label,
    _VSep,
)

from .c24_support import display_name
from .importer import ImportRequest, ImportWorker
from .units import SOURCE_UNITS
from .workspace import Workspace

FACTORY_STYLE = """
QWidget { background: #f0f0f0; color: #222; font-family: Segoe UI; font-size: 12px; }
QDialog, QScrollArea, QScrollArea > QWidget > QWidget { background: #f0f0f0; }
QLabel { background: transparent; color: #222; }
QPushButton, QComboBox, QSpinBox, QDoubleSpinBox, QLineEdit { background: white; color: #222; border: 1px solid #b0b0b0; border-radius: 0px; padding: 4px; min-height: 20px; }
QPushButton:hover { background: #e5e5e5; border-color: #0078d4; }
QPushButton:disabled, QComboBox:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled { color: #999; background: #e8e8e8; }
QComboBox QAbstractItemView { background: white; color: #222; selection-background-color: #0078d4; selection-color: white; }
QSpinBox::up-button, QSpinBox::down-button, QDoubleSpinBox::up-button, QDoubleSpinBox::down-button { width: 16px; }
QProgressBar { background: white; border: 1px solid #b0b0b0; color: #222; }
QProgressBar::chunk { background: #0078d4; }
"""

def _quantity_arrow_icon(step):
    """Explicit colours keep quantity arrows readable in light dialogs."""
    icon = QIcon()
    points = ((2, 8), (6, 3), (10, 8)) if step > 0 else ((2, 4), (6, 9), (10, 4))
    for mode, color in ((QIcon.Mode.Normal, '#3c3c3c'),
                        (QIcon.Mode.Active, '#3c3c3c'),
                        (QIcon.Mode.Selected, '#3c3c3c'),
                        (QIcon.Mode.Disabled, '#999999')):
        pixmap = QPixmap(12, 12)
        pixmap.fill(Qt.GlobalColor.transparent)
        painter = QPainter(pixmap)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor(color))
        painter.drawPolygon(QPolygon([QPoint(x, y) for x, y in points]))
        painter.end()
        icon.addPixmap(pixmap, mode, QIcon.State.Off)
    return icon


def change_quantity(spin, delta):
    spin.interpretText()
    spin.setValue(max(spin.minimum(), min(spin.maximum(), spin.value()+delta)))


class FactoryController(QObject):
    def __init__(self, window, dependencies):
        super().__init__(window)
        self.window = window
        self.dependencies = dependencies
        self.workspace = Workspace()
        self._factory_settings = QSettings('SmartGrid', 'FactoryMode')
        self.automatic_mesh_repair = self._factory_settings.value('automatic_mesh_repair', True, type=bool)
        self._factory_settings.remove("processing_mode")
        if self._factory_settings.value("fixed_floor",False,type=bool):
            from .layout import validate_floor
            try:
                cfg=replace(self.workspace.layout_config,floor_x=self._factory_settings.value("floor_x",10000.,type=float),floor_y=self._factory_settings.value("floor_y",6000.,type=float),edge=self._factory_settings.value("floor_edge",0.,type=float))
                validate_floor(cfg); self.workspace.layout_config=cfg
            except (ValueError,TypeError): pass
        self._import_cache = WeakValueDictionary()
        self.worker = None
        self.mount_worker = None
        self._mount_result = None
        self._mount_error = None
        self.validation_worker = None
        self.validation_dialog = None
        self.manual_mount_id = None
        self.scene = None
        self.setup_panel = None
        self.errors = []
        self.progress_dialog = None
        self._combo_rows = None
        self.closing = False
        self.defaults = self.workspace.global_settings
        self.defaults.pitch_mm=window._ribbon.get_spray_width_mm()
        self.defaults.standoff_mm=window._ribbon.get_standoff_mm()
        self.ribbon = QWidget()
        self.ribbon.setObjectName('FactoryRibbon')
        self.ribbon.setMinimumHeight(RIBBON_H)
        self.ribbon.setStyleSheet('#FactoryRibbon{background:#f0f0f0;border-top:2px solid #0078d4;border-bottom:1px solid #b0b0b0;}')
        bar = QHBoxLayout(self.ribbon); bar.setContentsMargins(4,0,4,0); bar.setSpacing(4)
        def group(title):
            g=_Group(title); bar.addWidget(_VSep()); bar.addWidget(g); return g
        def button(g,text,icon,callback):
            b=_large_btn(text,_make_icon(icon,20)); g.add(b); b.clicked.connect(callback); return b
        g=group('Workspace')
        self.add_button=button(g,'Open','open',self.open_files)
        self.manage_button=button(g,'Workpieces','settings',self.manage)
        self.manage_button.setCheckable(True); self.manage_button.setChecked(True)
        self.manage_button.setStyleSheet(_BTN_CSS)
        g=group('Source Units')
        from .unit_controls import SourceUnitControl
        self.source_units=SourceUnitControl(g); self.source_units.combo.setStyleSheet(_COMBO_CSS); g.add(self.source_units)
        self.source_units.requested.connect(self.change_source_unit)
        g=group('Layout')
        self.arrange_button=button(g,'Factory Setup','settings',self.set_setup_visible)
        self.arrange_button.setCheckable(True); self.arrange_button.setStyleSheet(_BTN_CSS)
        self.arrange_button.setToolTip('Arrange, mount, lock and validate in one panel')
        self.pick_mount_button=button(g,'Pick Contact','settings',self.pick_mount)
        self.pick_mount_button.setCheckable(True); self.pick_mount_button.setStyleSheet(_BTN_CSS)
        self.pick_mount_button.setToolTip('Select one visible workpiece, then click a mounting triangle')
        g=group('Display')
        display=QVBoxLayout(); display.setContentsMargins(2,0,2,0); display.setSpacing(6); g.add_layout(display)
        self.stands_button=QCheckBox('Show Stands'); self.stands_button.setStyleSheet(_CHK_CSS)
        self.stands_button.setChecked(True); self.stands_button.toggled.connect(self.toggle_stands); display.addWidget(self.stands_button)
        self.floor_button=QCheckBox('Show Floor'); self.floor_button.setStyleSheet(_CHK_CSS)
        self.floor_button.setChecked(True); self.floor_button.toggled.connect(self.toggle_floor); display.addWidget(self.floor_button)
        self.stands_button.setToolTip('Visibility only; physical fixture geometry remains in validation')
        self.floor_button.setToolTip('Visibility only; physical floor checks remain active')
        g=group('View')
        self.fit_selected_button=button(g,'Fit Selected','settings',self.fit_selected)
        self.fit_button=button(g,'Fit All','settings',self.fit_all)
        g=group('Path Scope')
        scope_layout=QVBoxLayout(); scope_layout.setContentsMargins(0,0,0,0); scope_layout.setSpacing(3); g.add_layout(scope_layout)
        self.path_scope=QComboBox(); self.path_scope.setStyleSheet(_COMBO_CSS); self.path_scope.addItems(['Global','Selected']); scope_layout.addWidget(self.path_scope)
        self.reset_path_button=QPushButton('Reset to Global'); self.reset_path_button.setStyleSheet(FACTORY_STYLE); self.reset_path_button.clicked.connect(self.reset_selected_path); scope_layout.addWidget(self.reset_path_button)
        self.path_scope.currentIndexChanged.connect(lambda _: self.refresh())
        g=group('Path Settings')
        from .layout_ui import SpinField
        form=QFormLayout(); form.setContentsMargins(0,0,0,0); form.setVerticalSpacing(2); g.add_layout(form)
        self.mode=QComboBox(); self.mode.setStyleSheet(_COMBO_CSS); self.mode.addItems(['Adaptive','Conform','Mesh Flow']); form.addRow(_row_label('Mode'),self.mode)
        self.pitch=SpinField(self.defaults.pitch_mm,0.1,1e7,focused_wheel=True); form.addRow(_row_label('Pitch'),self.pitch)
        self.standoff=SpinField(self.defaults.standoff_mm,0.,1e7,focused_wheel=True); form.addRow(_row_label('Standoff'),self.standoff)
        self.mode.currentTextChanged.connect(lambda value: self._edit_settings('mode',value))
        self.pitch.spin.valueChanged.connect(lambda value: self._edit_settings('pitch_mm',value))
        self.standoff.spin.valueChanged.connect(lambda value: self._edit_settings('standoff_mm',value))
        g=group('Export')
        from PySide6.QtWidgets import QGridLayout, QSizePolicy

        from app.ui.ribbon import _small_btn
        export_grid=QGridLayout(); export_grid.setContentsMargins(0,0,0,0)
        export_grid.setHorizontalSpacing(4); export_grid.setVerticalSpacing(4)
        export_grid.setAlignment(Qt.AlignmentFlag.AlignVCenter)
        self.export_buttons={}
        for i,(key,label) in enumerate((('json','JSON'),('csv','CSV'),('olp','OLP'),('stl','Mesh'),('full_pack','Full Pack'))):
            b=_small_btn(label,_make_icon('export',16))
            b.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
            b.setAccessibleName('Factory Export '+label)
            b.setToolTip('Export Factory geometric preview; executable formats blocked')
            b.setMinimumSize(66,28); b.setSizePolicy(QSizePolicy.Policy.Preferred,QSizePolicy.Policy.Fixed)
            # Use the identical command for the menu and ribbon; standalone test hosts
            # may not provide MainWindow's actions.
            action=getattr(window,'_factory_export_actions',{}).get(key)
            if action is not None:
                b.clicked.connect(action.trigger)
            else:
                b.clicked.connect(lambda checked=False,key=key: self._export_preview(key))
            self.export_buttons[key]=b
            export_grid.addWidget(b,i//3,i%3)
        g.add_layout(export_grid)
        bar.addWidget(_VSep()); bar.addStretch(1)
        self.container=QWidget(window.centralWidget())
        self.container_layout=QHBoxLayout(self.container)
        self.container_layout.setContentsMargins(0,0,0,0); self.container_layout.setSpacing(0)
        self.panel=QWidget(self.container); self.panel.setObjectName('FactoryWorkpieceManager')
        self.panel.setMinimumWidth(0)
        self.sidebars=None
        self.panel.setStyleSheet(FACTORY_STYLE+'#FactoryWorkpieceManager{border-right:1px solid #b0b0b0;}')
        self.container_layout.addWidget(self.panel)
        layout=QVBoxLayout(self.panel); layout.setContentsMargins(6,6,6,6); layout.setSpacing(5)
        self.heading=QLabel('Workpieces'); self.heading.setStyleSheet('font-weight:700;'); layout.addWidget(self.heading)
        self.search=QLineEdit(); self.search.setPlaceholderText('Search workpieces…'); layout.addWidget(self.search)
        self.list=QListWidget(); self.list.setSelectionMode(QAbstractItemView.SelectionMode.ExtendedSelection)
        self.list.setStyleSheet('QListWidget{background:white;color:#222;} QListWidget::item:selected{background:#0078d4;color:white;}')
        self.list.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.list.setTextElideMode(Qt.TextElideMode.ElideRight)
        self.list.setMinimumHeight(72)
        layout.addWidget(self.list,1)
        self.counts=QLabel(); self.counts.setWordWrap(True); layout.addWidget(self.counts)
        self.path_status=QLabel(); self.path_status.setWordWrap(True); layout.addWidget(self.path_status)
        self.path_button=QPushButton('Edit Selected Path'); self.path_button.clicked.connect(self.configure_individual_path); layout.addWidget(self.path_button)
        self.direct_mount_cancel=QPushButton('Cancel Mounting'); self.direct_mount_cancel.clicked.connect(self.cancel_setup_operation); self.direct_mount_cancel.hide(); layout.addWidget(self.direct_mount_cancel)
        from .c2_gui import RouteUI
        self.c2_ui=RouteUI(self,layout)
        self.panel_preference=True
        self.delete_action=QAction('Remove selected workpieces',window)
        self.delete_action.setShortcut('Delete')
        self.delete_action.setShortcutContext(Qt.ShortcutContext.WindowShortcut)
        self.delete_action.triggered.connect(self.delete_selected)
        window.addAction(self.delete_action); self.delete_action.setEnabled(False)
        self.search.textChanged.connect(self._filter)
        self.list.itemSelectionChanged.connect(self._list_selection)
        self.list.itemChanged.connect(self._visibility_changed)
        self.list.itemDoubleClicked.connect(lambda item:self.fit_selected())
        self.list.setContextMenuPolicy(Qt.ContextMenuPolicy.PreventContextMenu)
        # Qt's standard item view selects on right press; intercept it before selection changes.
        self._list_viewport = self.list.viewport()
        self._list_viewport.installEventFilter(self)
        # One application-level focus-aware handler covers sidebar and VTK
        # viewport. Existing Qt shortcuts, including text selection, survive.
        QApplication.instance().installEventFilter(self)
        self.refresh()

    def _export_preview(self, key):
        from app.animation.controller import close_preview
        close_preview(self.window)
        from .d_export_ui import run
        run(self,key)

    @property
    def busy(self):
        return self.worker is not None or self.validation_worker is not None or self.mount_worker is not None or (getattr(self,"c2_ui",None) is not None and self.c2_ui.worker is not None)

    def create_scene(self):
        if self.scene is None:
            from .scene import FactoryScene
            try:
                self.scene=FactoryScene(self.activate, self.context_menu, mount_pick=self.mount_triangle, parent=self.container)
                from .manual_scene import ManualInteraction
                self.scene.manual_interaction=ManualInteraction(self.scene,self)
                self.scene.apply_colors(self.window._current_colors)
                from .layout_ui import FactorySetupPanel
                self.setup_panel=FactorySetupPanel(self,FACTORY_STYLE)
                from .c21_sidebars import SidebarLayout
                self.sidebars=SidebarLayout(self)
            except Exception:
                # Never leave a partially initialized scene as the next mode's owner.
                if self.scene is not None:
                    self.scene.shutdown()
                    self.scene.deleteLater()
                if self.setup_panel is not None: self.setup_panel.deleteLater()
                self.scene=self.setup_panel=self.sidebars=None
                self.panel.setParent(self.container)
                if self.container_layout.indexOf(self.panel)<0: self.container_layout.addWidget(self.panel)
                raise
        return self.scene

    def configure_factory_settings(self, checked=False):
        if self.busy or self.closing: return
        dialog=QDialog(self.window); dialog.setWindowTitle('Factory Mode Settings'); dialog.setStyleSheet(FACTORY_STYLE)
        layout=QVBoxLayout(dialog)
        repair=QCheckBox('Automatic Mesh Repair'); repair.setChecked(self.automatic_mesh_repair)
        layout.addWidget(repair)
        note=QLabel('Analyze mesh topology on import. Display exact-coordinate repairs and orange inferred closure patches when available. Orange patches are display-only; original source and paintable triangles are retained. Open or ambiguous components remain unresolved. Applies to subsequent imports.')
        note.setWordWrap(True); layout.addWidget(note)
        cfg=self.workspace.layout_config
        floor=QCheckBox("Fixed factory floor (unchecked = Automatic)"); floor.setChecked(cfg.floor_x is not None); layout.addWidget(floor)
        form=QFormLayout(); layout.addLayout(form)
        def dimension(label,value,minimum):
            spin=QDoubleSpinBox(); spin.setRange(minimum,1e9); spin.setDecimals(2); spin.setValue(value); spin.setSuffix(" mm"); form.addRow(label,spin); return spin
        x=dimension("Floor X",cfg.floor_x or 10000.,1.); y=dimension("Floor Y",cfg.floor_y or 6000.,1.); edge=dimension("Edge clearance",cfg.edge,0.)
        for spin in (x,y,edge): spin.setEnabled(floor.isChecked() and not self.workspace.layout_locked); floor.toggled.connect(spin.setEnabled)
        floor.setEnabled(not self.workspace.layout_locked)
        buttons=QDialogButtonBox(QDialogButtonBox.StandardButton.Ok|QDialogButtonBox.StandardButton.Cancel)
        buttons.rejected.connect(dialog.reject); layout.addWidget(buttons)
        def apply_settings():
            for spin in (x,y,edge): spin.interpretText()
            updated=replace(cfg,floor_x=x.value() if floor.isChecked() else None,floor_y=y.value() if floor.isChecked() else None,edge=edge.value() if floor.isChecked() else 0.)
            if updated!=cfg:
                if self.workspace.layout_locked: QMessageBox.warning(dialog,"Factory floor","Unlock positions before changing the floor."); return
                try: self.workspace.configure_layout(updated,False)
                except ValueError as exc: QMessageBox.warning(dialog,"Factory floor",str(exc)); return
            for key,value in (("fixed_floor",floor.isChecked()),("floor_x",x.value()),("floor_y",y.value()),("floor_edge",edge.value())): self._factory_settings.setValue(key,value)
            self.refresh()
            self.automatic_mesh_repair=repair.isChecked()
            self._factory_settings.setValue('automatic_mesh_repair',self.automatic_mesh_repair)
            self._factory_settings.sync()
            dialog.accept()
        buttons.accepted.connect(apply_settings)
        dialog.exec()

    def open_files(self, checked=False):
        if self.busy: return
        if self.workspace.layout_locked:
            QMessageBox.information(self.window,'Factory arrangement','Unlock positions in Factory Setup before loading more models.'); return
        paths,_=QFileDialog.getOpenFileNames(self.window,'Select Factory Workpieces','', 'Mesh Files (*.stl *.obj *.step *.stp)')
        self.request_files(paths)

    def request_files(self, paths):
        if self.closing or self.busy or not paths: return
        if self.workspace.layout_locked:
            QMessageBox.information(self.window,'Factory arrangement','Unlock positions in Factory Setup before loading more models.'); return
        paths=list(dict.fromkeys(paths))
        dialog=QDialog(self.window); dialog.setWindowTitle('Add Factory Workpieces'); dialog.setStyleSheet(FACTORY_STYLE)
        layout=QVBoxLayout(dialog); scroll=QScrollArea(); scroll.setWidgetResizable(True)
        content=QWidget(); content.setAutoFillBackground(True); form=QFormLayout(content); rows=[]
        for path in paths:
            row=QWidget(); h=QHBoxLayout(row); h.setContentsMargins(0,0,0,0)
            quantity=QSpinBox(); quantity.setRange(1,99); quantity.setValue(1)
            quantity.setButtonSymbols(QAbstractSpinBox.ButtonSymbols.NoButtons)
            # Non-default tool buttons cannot accept the import dialog on click.
            minus=QToolButton(row); plus=QToolButton(row)
            for btn,step in ((plus,1),(minus,-1)):
                btn.setIcon(_quantity_arrow_icon(step)); btn.setIconSize(QSize(12,12)); btn.setFixedSize(20,18)
                btn.setAutoRepeat(True); btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
                btn.setStyleSheet(_BTN_CSS)
                btn.clicked.connect(lambda checked=False,q=quantity,d=step: change_quantity(q,d))
            minus.setAccessibleName('Decrease quantity'); plus.setAccessibleName('Increase quantity')
            arrows=QVBoxLayout(); arrows.setContentsMargins(0,0,0,0); arrows.setSpacing(0); arrows.addWidget(plus); arrows.addWidget(minus)
            axis=QComboBox(); axis.addItems(['X','Y','Z']); axis.setCurrentIndex(2)
            h.addWidget(QLabel('Quantity')); h.addWidget(quantity); h.addLayout(arrows)
            h.addWidget(QLabel('Up-axis')); h.addWidget(axis)
            label=QLabel(Path(path).name); label.setToolTip(path); label.setWordWrap(True); form.addRow(label,row)
            rows.append((path,quantity,axis))
        scroll.setWidget(content); layout.addWidget(scroll)
        buttons=QDialogButtonBox(QDialogButtonBox.StandardButton.Ok|QDialogButtonBox.StandardButton.Cancel)
        def accept_import():
            try:
                for path,quantity,axis in rows:
                    quantity.interpretText()
                    if not Path(path).is_file() or Path(path).suffix.lower() not in ('.stl','.obj','.step','.stp'):
                        raise ValueError(f'Unavailable or unsupported source file: {path}')
                    if axis.currentIndex() not in (0,1,2) or not 1<=quantity.value()<=99:
                        raise ValueError('Choose valid quantity and up-axis')
            except (ValueError, OSError) as exc:
                QMessageBox.warning(dialog,'Import settings',str(exc)); return
            dialog.accept()
        buttons.accepted.connect(accept_import); buttons.rejected.connect(dialog.reject); layout.addWidget(buttons)
        dialog.resize(650,min(580,130+50*len(rows)))
        if dialog.exec()!=QDialog.DialogCode.Accepted: return
        requests=[ImportRequest(p,q.value(),a.currentIndex(),"AUTO") for p,q,a in rows]
        try: self.start_import(requests)
        except Exception as exc: QMessageBox.warning(self.window, 'Import failed', str(exc))

    def start_import(self, requests):
        if self.closing or self.busy or self.workspace.layout_locked: return
        self.errors=[]
        self._unit_cancelled=False
        worker=ImportWorker(requests,self.dependencies,self,repair=self.automatic_mesh_repair,cache=self._import_cache)
        self.worker=worker
        self._unit_replacement=any(getattr(request,'replacement_id',None) is not None for request in requests)
        self._unit_replacement_results={}
        self._unit_batch_selection=set(self.workspace.selected_ids)
        if not self._unit_replacement:self._unit_batch_unchanged={}
        self._pending_unit_request=next((r.source_unit for r in requests if getattr(r,'replacement_id',None) is not None),None)
        queued=Qt.ConnectionType.QueuedConnection
        worker.loaded.connect(self._loaded,queued)
        worker.failed.connect(self._failed,queued)
        if not self._unit_replacement:
            progress=QProgressDialog('Preparing workpieces…','Cancel',0,0,self.window)
            progress.setWindowTitle('Import Factory Workpieces'); progress.setStyleSheet(FACTORY_STYLE)
            progress.setWindowModality(Qt.WindowModality.WindowModal)
            progress.setAutoClose(False); progress.setAutoReset(False); progress.setMinimumDuration(0)
            progress.canceled.connect(self.cancel); self.progress_dialog=progress
            progress.show()
        worker.progress.connect(self._progress,queued)
        worker.finished.connect(self._finished,queued)
        try:
            self.refresh(); worker.start()
        except Exception:
            self.worker=None; worker.deleteLater()
            if self.progress_dialog is not None:
                self.progress_dialog.hide(); self.progress_dialog.deleteLater(); self.progress_dialog=None
            self._pending_unit_request=None; self._unit_replacement=False
            self.refresh()
            raise

    def change_source_unit(self,requested):
        w=self.workspace
        self._unit_feedback=None
        selected=[m for m in w.ordered_models() if m.model_id in w.selected_ids and m.source_unit not in (None,'STEP')]
        if self.busy or not selected:
            self.refresh();self.window.statusBar().showMessage('Select mesh workpieces and finish any active operation before changing source units.',7000);return
        from .unit_detector import existing_unit_evidence, resolve_import_unit
        try:
            requests=[]; unchanged={}
            for m in selected:
                detection=existing_unit_evidence(m.unit_resolution,m.source_unit,m.geometry.trimesh_mesh.vertices)
                resolution=resolve_import_unit(detection,requested)
                if resolution.unit==m.source_unit:
                    if resolution!=m.unit_resolution:unchanged[m.model_id]=(m.geometry,resolution)
                    continue
                if w.layout_locked:raise ValueError('Unlock positions before changing physical source scale.')
                if m.fixture is not None:raise ValueError('Remove the stand before changing the physical source scale.')
                requests.append(ImportRequest(m.source,1,m.geometry.up_axis,requested,replacement_id=m.model_id,
                    previous_geometry=m.geometry,previous_unit=m.source_unit,previous_resolution=m.unit_resolution,replacement_revision=w.revision))
            if not requests:
                if unchanged:
                    w.commit_unit_changes(w.propose_unit_changes(unchanged,revision=w.revision),revision=w.revision)
                self.refresh();self.window.statusBar().showMessage('Source units updated; physical scale unchanged.',7000);return
        except Exception as exc:
            detail=f'{type(exc).__name__}: {exc}'
            self._unit_feedback=(set(w.selected_ids),'Scale not applied',detail)
            self.refresh();self.window.statusBar().showMessage(detail);return
        self._unit_batch_unchanged=unchanged
        try:
            self.start_import(requests)
        except Exception as exc:
            import logging
            logging.getLogger(__name__).exception('Factory source-scale startup failed')
            worker=getattr(self,'worker',None)
            if worker is not None and not worker.isRunning():
                self.worker=None;worker.deleteLater()
            self._pending_unit_request=None;self._unit_replacement=False
            self._unit_batch_unchanged={};self._unit_replacement_results={}
            detail=f'{type(exc).__name__}: {exc}'
            self._unit_feedback=(set(w.selected_ids),'Scale not applied',detail)
            self.refresh();self.window.statusBar().showMessage(detail)

    def _commit_unit_replacements(self,worker):
        """Publish a completed replacement batch only after every worker result arrives."""
        w=self.workspace
        if self.errors or getattr(self,'_unit_cancelled',False) or worker.isInterruptionRequested():return
        requests=worker.requests
        expected={r.replacement_id for r in requests}
        results=self._unit_replacement_results
        if set(results)!=expected:raise ValueError('Incomplete source-unit result; previous geometry retained')
        revision=requests[0].replacement_revision
        if set(w.selected_ids)!=self._unit_batch_selection:raise ValueError('Selection changed during source-unit processing')
        replacements=dict(self._unit_batch_unchanged)
        replacements.update(results)
        proposal=w.propose_unit_changes(replacements,revision=revision,allow_layout_conflict=True)
        candidates={mid:candidate for mid,candidate in proposal[0].items() if candidate.geometry is not w.get(mid).geometry}
        self.scene.replace_workpiece_geometries(candidates,lambda:w.commit_unit_changes(proposal,revision=revision))

    def _progress(self, message):
        if getattr(self, "sender", lambda: None)() not in (None, self.worker): return
        self.window.statusBar().showMessage(message)
        if self.progress_dialog is not None and self.worker is not None and not self.worker.isInterruptionRequested():
            self.progress_dialog.setLabelText(message)

    def _loaded(self, request, geometry):
        if getattr(self, "sender", lambda: None)() not in (None, self.worker): return
        if self.closing or self.worker is None or self.worker.isInterruptionRequested(): return
        if getattr(request,'replacement_id',None) is not None:
            mid=request.replacement_id
            if mid in self._unit_replacement_results:
                self._failed(request.path,'Duplicate source-unit result')
            else:self._unit_replacement_results[mid]=(geometry,request.unit_resolution)
            return
        added=[]
        try:
            models=self.workspace.make_instances(request.path,geometry,request.quantity,self.defaults,source_unit=request.source_unit)
            for model in models:model.unit_resolution=getattr(request,'unit_resolution',None)
            manual_transforms=None;manual_cfg=None
            if self.workspace.layout_config.manual:
                from .manual_layout import resolve_local_layout
                from .workspace import rigid_matrix
                all_models=(*self.workspace.ordered_models(),*models)
                manual_transforms,_=resolve_local_layout(all_models,self.workspace.layout_config)
                manual_transforms={mid:rigid_matrix(T) for mid,T in manual_transforms.items()}
                manual_cfg=self.workspace._manual_grid_after(all_models,manual_transforms)
            for model in models:
                if manual_transforms is not None:model.transform=manual_transforms[model.model_id]
                self.workspace.add(model)
                try: self.scene.add_workpiece(model)
                except Exception:
                    self.workspace.remove(model.model_id); raise
                added.append(model.model_id)
            if manual_transforms is not None:
                self.workspace._apply_layout(manual_transforms,None)
                self.workspace.layout_config=manual_cfg
                self.workspace.c1.sync()
        except Exception as exc:
            for mid in reversed(added):
                self.scene.remove_workpiece(mid); self.workspace.remove(mid)
            self._failed(request.path,str(exc))
        else:
            try: self.window._recent_models_menu.record(request.path)
            except Exception:
                import logging
                logging.getLogger(__name__).warning("Recent model recording failed", exc_info=True)
        self.refresh()

    def _failed(self,path,message):
        if getattr(self, "sender", lambda: None)() not in (None, self.worker): return
        self.errors.append(f'{path}: {message}')

    def _finished(self):
        if getattr(self, "sender", lambda: None)() not in (None, self.worker): return
        if self.closing: return
        worker=self.worker
        if worker is None: return
        replacing=getattr(self,'_unit_replacement',False)
        cancelled=getattr(self,'_unit_cancelled',False) or worker.isInterruptionRequested()
        if replacing and not cancelled:
            try:self._commit_unit_replacements(worker)
            except Exception as exc:
                import logging
                logging.getLogger(__name__).exception('Factory source-scale publication failed')
                self.errors.append(f'{type(exc).__name__}: {exc}')
        self.worker=None; worker.deleteLater()
        if self.progress_dialog is not None:
            self.progress_dialog.hide(); self.progress_dialog.deleteLater(); self.progress_dialog=None
        if not replacing:
            try: self.workspace.arrange_preview()
            except ValueError as exc: self.errors.append(str(exc))
        self._pending_unit_request=None
        self._unit_replacement=False
        if replacing:
            selected=set(self.workspace.selected_ids)
            if self.errors:
                names=', '.join(self.workspace.get(mid).name for mid in selected)
                detail=f'Source unit not applied ({names}): '+'; '.join(self.errors)
                self._unit_feedback=(selected,'Scale not applied',detail)
            elif cancelled:
                detail='Source unit change cancelled; previous geometry retained.'
                self._unit_feedback=(selected,'Scale cancelled',detail)
            else:
                ids=tuple(self._unit_replacement_results)
                cfg=self.workspace.layout_config
                from .manual_layout import layout_problems
                if cfg.floor_x is not None and layout_problems(self.workspace.ordered_models(),cfg):
                    detail='Source scale applied. Fixed floor or spacing conflict: adjust the arrangement or floor before locking.'
                    self._unit_feedback=(selected,'Scale applied · floor conflict',detail)
                elif len(ids)==1:
                    model=self.workspace.get(ids[0])
                    dimensions=' × '.join(f'{v:.5g}' for v in model.geometry.bbox_max-model.geometry.bbox_min)
                    detail=f'Source unit applied: {model.source_unit} | {dimensions} mm'
                else:detail=f'Source units applied to {len(ids)} workpieces.'
            try:
                self.refresh()
                if self.scene and not self.errors and not cancelled:
                    # Fit new dimensions without changing viewing direction.
                    self.scene.fit_all()
            except Exception as exc:
                import logging
                logging.getLogger(__name__).exception('Factory source-scale viewport refresh failed')
                detail+=f' | View refresh failed: {type(exc).__name__}: {exc}'
                self._unit_feedback=(selected,'View refresh failed',detail)
            self.window.statusBar().showMessage(detail)
        else:
            self.refresh()
            if self.scene:self.scene.home_and_fit()
            if self.errors:QMessageBox.warning(self.window,'Factory import findings','\n'.join(self.errors))
        self._unit_replacement_results={}; self._unit_batch_unchanged={}

    def cancel(self,checked=False):
        if self.worker:
            if getattr(self,'_unit_replacement',False):self._unit_cancelled=True
            self.worker.requestInterruption()
            self.window.statusBar().showMessage('Cancelling after current native loading operation…')

    def shutdown(self):
        if getattr(self, "_shutdown_complete", False): return
        self.closing=True
        viewport, self._list_viewport = self._list_viewport, None
        if viewport is not None and isValid(viewport):
            viewport.removeEventFilter(self)
        # The shutdown method is also exercised as an isolated function by
        # legacy lifecycle regression tests. In that context QApplication is
        # intentionally absent from the test namespace.
        qt_app_class=globals().get('QApplication')
        app=qt_app_class.instance() if qt_app_class is not None else None
        if app is not None: app.removeEventFilter(self)
        if self.worker:
            self.worker.requestInterruption(); self.worker.wait()
        if self.validation_worker:
            self.validation_worker.requestInterruption(); self.validation_worker.wait()
        if getattr(self, "mount_worker", None):
            self.mount_worker.requestInterruption(); self.mount_worker.wait()
        if self.validation_dialog is not None: self.validation_dialog.hide()
        if self.progress_dialog is not None: self.progress_dialog.hide()
        if getattr(self,"c2_ui",None) is not None: self.c2_ui.shutdown()
        if self.scene: self.scene.shutdown()
        self._shutdown_complete=True

    def select_all_factory(self):
        if self.busy or not getattr(self.window,'_factory_active',False): return
        ids=[m.model_id for m in self.workspace.ordered_models()]
        if not ids: return
        self.workspace.select(ids,self.workspace.active_id)
        self.refresh()

    def eventFilter(self,obj,event):
        if self.closing or not isValid(self.list):
            return False
        if (event.type()==QEvent.Type.KeyPress and
                getattr(self.window,'_factory_active',False) and not self.busy and
                QApplication.activeModalWidget() is None and
                QApplication.activePopupWidget() is None and
                QApplication.activeWindow() is self.window):
            from PySide6.QtWidgets import QAbstractSpinBox, QPlainTextEdit, QTextEdit
            focus=QApplication.focusWidget()
            editor=(QLineEdit,QTextEdit,QPlainTextEdit,QAbstractSpinBox)
            # Do not intercept keys in text, editable combos, dialog menus or
            # other applications. Ctrl+A continues to select text normally.
            editing=focus is not None and (isinstance(focus,editor) or
                isinstance(focus.parentWidget(),QAbstractSpinBox))
            if (not editing and event.key()==Qt.Key.Key_A and
                    event.modifiers()==Qt.KeyboardModifier.ControlModifier):
                self.select_all_factory()
                return True
            if (not editing and event.key()==Qt.Key.Key_Escape and
                    event.modifiers()==Qt.KeyboardModifier.NoModifier and
                    self.manual_mount_id is not None):
                self.cancel_mount_pick()
                return True
        if obj is self._list_viewport and event.type() in (QEvent.Type.MouseButtonPress,QEvent.Type.MouseButtonRelease) and event.button()==Qt.MouseButton.RightButton:
            if event.type()==QEvent.Type.MouseButtonRelease: self._list_menu(event.position().toPoint())
            return True
        return super().eventFilter(obj,event)

    def set_workspace_visible(self,enabled):
        if not enabled: self.cancel_mount_pick()
        if self.sidebars is None: self.panel.setVisible(bool(enabled and self.panel_preference))
        elif enabled: self.sidebars.apply(force=True)
        self.delete_action.setEnabled(bool(enabled and not self.busy and self.workspace.selected_ids))

    def delete_selected(self,checked=False):
        if not getattr(self.window,'_factory_active',False) or self.busy:
            return
        focus=QApplication.focusWidget()
        if isinstance(focus,(QLineEdit,QAbstractSpinBox,QComboBox)) or (focus and any(w.isAncestorOf(focus) for w in (self.pitch,self.standoff,self.mode,self.path_scope,self.search))):
            return
        self.perform_action('Remove')

    def activate(self,mid,extend=False):
        if self.busy: return
        if mid is None:
            self.workspace.select(()); self.refresh(); return
        ids=set(self.workspace.selected_ids)
        if extend:
            if mid in ids: ids.remove(mid)
            else: ids.add(mid)
            self.workspace.select(ids,mid)
        else: self.workspace.activate(mid)
        self.refresh()

    def _list_selection(self):
        if self.busy: return
        ids={i.data(Qt.ItemDataRole.UserRole) for i in self.list.selectedItems()}
        current=self.list.currentItem()
        self.workspace.select(ids,current.data(Qt.ItemDataRole.UserRole) if current else None)
        self.refresh()

    def _visibility_changed(self,item):
        if self.busy: return
        self.workspace.set_visible(item.data(Qt.ItemDataRole.UserRole),item.checkState()==Qt.CheckState.Checked)
        self.rearrange()

    def _filter(self,*args):
        q=self.search.text().casefold()
        for i in range(self.list.count()):
            item=self.list.item(i); item.setHidden(q not in item.text().casefold())

    def _list_menu(self,pos):
        from app.ui.viewer import make_viewport_menu
        menu=make_viewport_menu(self.list); self.context_menu(menu)
        menu.exec(self.list.viewport().mapToGlobal(pos))

    def _edit_settings(self,key,value):
        if self.busy or self.closing: return
        # Mixed is a presentation sentinel, never a model parameter.
        if value == 'Mixed' or (key in ('pitch_mm','standoff_mm') and (value<0 or (key=='pitch_mm' and value<=0))):
            self.refresh(); return
        if self.path_scope.currentText()=='Selected':
            ids=tuple(self.workspace.selected_ids)
            if not ids: return
            self.workspace.set_individual_path(ids,True,{key:value})
        else:
            self.workspace.set_global_path(**{key:value})
        self.refresh()

    def configure_individual_path(self,checked=False):
        if self.busy or not self.workspace.selected_ids: return
        self.path_scope.setCurrentText('Selected')
        self.mode.setFocus()

    def reset_selected_path(self,checked=False):
        if self.busy or not self.workspace.selected_ids: return
        self.workspace.set_individual_path(tuple(self.workspace.selected_ids),False)
        self.refresh()

    def _sync_path_controls(self,models):
        selected=[m for m in models if m.model_id in self.workspace.selected_ids]
        with QSignalBlocker(self.path_scope):
            self.path_scope.model().item(1).setEnabled(bool(selected))
            if not selected: self.path_scope.setCurrentIndex(0)
        individual=self.path_scope.currentText()=='Selected'
        settings=[m.settings for m in selected] if individual else [self.defaults]
        with QSignalBlocker(self.mode),QSignalBlocker(self.pitch.spin),QSignalBlocker(self.standoff.spin):
            modes={x.mode for x in settings}
            mixed_index=self.mode.findText('Mixed')
            if mixed_index>=0: self.mode.removeItem(mixed_index)
            if len(modes)>1:
                self.mode.addItem('Mixed'); self.mode.setCurrentText('Mixed')
                self.mode.model().item(self.mode.count()-1).setEnabled(False)
            else: self.mode.setCurrentText(next(iter(modes)))
            for field,key,minimum in ((self.pitch,'pitch_mm',0.1),(self.standoff,'standoff_mm',0.0)):
                values={getattr(x,key) for x in settings}
                mixed=len(values)>1
                field.spin.setMinimum(-0.1 if mixed else minimum)
                field.spin.setSpecialValueText('Mixed' if mixed else '')
                field.setValue(-0.1 if mixed else next(iter(values)))
        self.path_scope.setEnabled(not self.busy)
        for control in (self.mode,self.pitch,self.standoff):
            control.setEnabled(not self.busy)
            control.setToolTip('Changes only this parameter on selected workpieces.' if individual else 'Applies to workpieces using global settings, including future imports.')
        self.reset_path_button.setEnabled(individual and not self.busy and any(m.individual_path for m in selected))

    def refresh(self):
        models=self.workspace.ordered_models(); m=self.workspace.active
        rows=tuple((x.model_id,x.name,x.visible,x.individual_path) for x in models)
        with QSignalBlocker(self.list):
            if rows!=self._combo_rows:
                self.list.clear()
                for mid,name,visible,individual in rows:
                    item=QListWidgetItem(name+ (" [Individual]" if individual else "")); item.setData(Qt.ItemDataRole.UserRole,mid)
                    item.setFlags(item.flags()|Qt.ItemFlag.ItemIsUserCheckable)
                    item.setCheckState(Qt.CheckState.Checked if visible else Qt.CheckState.Unchecked)
                    item.setToolTip(name+('' if visible else ' (hidden)')); self.list.addItem(item)
                self._combo_rows=rows
            for i in range(self.list.count()):
                item=self.list.item(i); mid=item.data(Qt.ItemDataRole.UserRole); model=self.workspace.get(mid)
                item.setSelected(mid in self.workspace.selected_ids)
                kind='Individual' if model.individual_path else 'Global'
                unit=model.source_unit or 'Unconfirmed'
                resolution=getattr(model,'unit_resolution',None)
                if resolution is not None:unit+=f' ({resolution.status})'
                topology=getattr(model.geometry,'topology_report',None)
                topology_text=(topology.summary()+f'\nRepresentation: {topology.representation} · intent {model.surface_intent}' if topology is not None else 'Topology: not analyzed')
                item.setText(display_name(self.workspace,model)+(' [Individual]' if model.individual_path else '')+(' · '+topology.status if topology is not None else ''))
                item.setToolTip(f'{display_name(self.workspace,model)}\n{kind} · {model.settings.mode}\nPitch {model.settings.pitch_mm:g} mm · Standoff {model.settings.standoff_mm:g} mm\nSource units: {unit}\n{topology_text}'+('' if model.visible else '\nHidden'))
            self._filter()
        single=m is not None and len(self.workspace.selected_ids)==1
        if hasattr(self,'source_units'):
            selected=[x for x in models if x.model_id in self.workspace.selected_ids]
            reason='Unlock positions before changing physical scale.' if self.workspace.layout_locked else (
                'Remove selected stands before changing physical scale.' if any(x.fixture is not None and x.source_unit in SOURCE_UNITS for x in selected) else None)
            self.source_units.present_selection(selected,not self.busy and reason is None,
                pending=getattr(self,'_pending_unit_request',None),unavailable_reason=reason)
            feedback=getattr(self,'_unit_feedback',None)
            if feedback and not self.busy and feedback[0]==set(self.workspace.selected_ids):
                if feedback[1]=='Scale applied · floor conflict':
                    from .manual_layout import layout_problems
                    cfg=self.workspace.layout_config
                    if cfg.floor_x is None or not layout_problems(models,cfg):
                        self._unit_feedback=None;feedback=None
                if feedback:
                    self.source_units.status.setText(feedback[1])
                    self.source_units.status.setToolTip(feedback[2])
                    self.source_units.combo.setToolTip(self.source_units.combo.toolTip()+'\n'+feedback[2])
            elif feedback and feedback[0]!=set(self.workspace.selected_ids):self._unit_feedback=None
        self._sync_path_controls(models)
        overrides=sum(x.individual_path for x in models)
        self.path_status.setText(f'{len(models)-overrides} global · {overrides} individual')
        self.path_button.setEnabled(bool(self.workspace.selected_ids) and not self.busy)
        self.list.setEnabled(not self.busy); self.add_button.setEnabled(not self.busy and not self.workspace.layout_locked)
        cancel_mount=getattr(self,'direct_mount_cancel',None)
        if cancel_mount is not None:
            direct=self.mount_worker is not None and getattr(self.mount_worker,'mount_selection',None) is not None
            cancel_mount.setVisible(direct)
            cancel_mount.setEnabled(direct and not self.mount_worker.isInterruptionRequested())
        self.arrange_button.setEnabled(bool(models) and not self.busy)
        can_mount=bool(self.workspace.selected_ids) and self.workspace.layout_config.confirmed_mm and not self.workspace.layout_locked and not self.busy
        self.pick_mount_button.setEnabled(can_mount and single and m.visible)
        self.stands_button.setEnabled(bool(models) and not self.busy)
        self.floor_button.setEnabled(bool(models) and not self.busy)
        if self.manual_mount_id is not None and (not can_mount or not single or m.model_id!=self.manual_mount_id or not m.visible): self.cancel_mount_pick()
        self.fit_button.setEnabled(any(x.visible for x in models))
        self.fit_selected_button.setEnabled(any(x.visible and x.model_id in self.workspace.selected_ids for x in models))
        if self.scene:
            cfg=self.workspace.layout_config; self.scene.fixed_floor=(cfg.floor_x,cfg.floor_y) if cfg.floor_x is not None else None
            self.scene.manual_grid=cfg.manual_grid if cfg.manual else None
            self.scene.set_active(self.workspace.selected_ids)
        visible=sum(x.visible for x in models)
        self.counts.setText(f'{len(models)} total · {visible} visible · {len(models)-visible} hidden · {len(self.workspace.selected_ids)} selected')
        self.heading.setText(f'Workpieces ({len(models)})')
        if self.setup_panel is not None:
            self.setup_panel.sync()
            if self.sidebars is not None: self.sidebars.apply()
            elif not models and not self.busy: self.set_setup_visible(False)
        self.delete_action.setEnabled(bool(getattr(self.window,'_factory_active',False) and not self.busy and self.workspace.selected_ids))
        if getattr(self.window,'_factory_active',False) and not self.busy:
            plan=self.workspace.layout_plan
            grid=f' | {plan.rows} rows × {plan.columns} columns' if plan is not None else ''
            state='Locked' if self.workspace.layout_locked else 'Preview'
            status=self.workspace.layout_report.status.value
            eligible,_=self.generation_eligibility()
            preview='Phase C preview eligible; C2 geometric paths available' if eligible else 'Preview not eligible'
            self.window.statusBar().showMessage(f'Factory {state} | '+self.counts.text()+grid+f' | {status} | {preview} (C2)')
        if getattr(self,'c2_ui',None) is not None: self.c2_ui.sync()

    def rearrange(self):
        try: self.workspace.arrange_preview()
        except ValueError as exc: QMessageBox.warning(self.window,"Factory layout",str(exc))
        self.refresh(); self.fit_all()

    def fit_all(self,checked=False):
        if not self.closing and self.scene and any(m.visible for m in self.workspace.ordered_models()): self.scene.fit_all()

    def fit_selected(self,checked=False):
        if not self.closing and self.scene: self.scene.fit_models(self.workspace.selected_ids)

    def context_menu(self,menu):
        # Same menu for viewport and workpiece list; preserve existing command guards.
        models=self.workspace.ordered_models()
        selected=bool(self.workspace.selected_ids) and not self.busy
        chosen=[m for m in models if m.model_id in self.workspace.selected_ids]
        def submenu(title):
            child=menu.addMenu(title); child.setStyleSheet(menu.styleSheet()); return child
        menu.addAction(_make_icon('open',16),'Load Models',self.open_files).setEnabled(not self.busy and not self.workspace.layout_locked)
        menu.addSeparator()
        menu.addAction('Rename',lambda: self.perform_action('Rename')).setEnabled(selected and len(chosen)==1)
        visibility=submenu('Visibility')
        visibility.addAction('Hide Selected' if chosen and all(m.visible for m in chosen) else 'Show Selected',lambda: self.perform_action('Hide / Show')).setEnabled(selected)
        visibility.addAction('Restore Visibility' if self.workspace.isolated else 'Isolate Selected',lambda: self.perform_action('Isolate / Restore')).setEnabled(selected or (self.workspace.isolated and not self.busy))
        visibility.addAction('Show / Hide Stand',self.toggle_selected_stands).setEnabled(selected and any(m.fixture is not None for m in chosen))
        visibility.setEnabled(any(a.isEnabled() for a in visibility.actions()))
        representation=menu.addMenu('Geometry Type'); representation.setStyleSheet(menu.styleSheet())
        intents={m.surface_intent for m in chosen}
        representation.setEnabled(selected and not self.workspace.layout_locked)
        for label,intent in (('Automatic','AUTO'),('Open Surface','OPEN_SURFACE'),('Solid','SOLID')):
            action=representation.addAction(label,lambda checked=False,value=intent:self.set_representation(value))
            action.setCheckable(True); action.setChecked(intents=={intent})
        menu.addAction(_make_icon('clear',16),'Remove',lambda: self.perform_action('Remove')).setEnabled(selected)
        menu.addSeparator()
        path=submenu('Path Settings')
        path.addAction('Edit Selected',self.configure_individual_path).setEnabled(selected)
        path.addAction('Reset to Global',self.reset_selected_path).setEnabled(selected and any(m.individual_path for m in chosen))
        for key,label in (('selected','Generate Selected'),('all','Generate All')):
            button=getattr(self.c2_ui,key)
            path.addAction(label,button.click).setEnabled(button.isEnabled())
        path.setEnabled(any(a.isEnabled() for a in path.actions()))
        menu.addAction('Arrange',self.configure_arrangement).setEnabled(bool(models) and not self.busy)
        mountable=not self.busy and not self.workspace.layout_locked and self.workspace.layout_config.confirmed_mm
        mounting=submenu('Mounting')
        mounting.addAction('Mount Selected',lambda checked=False:self.direct_mount(False)).setEnabled(mountable and selected and any(m.fixture is None for m in chosen))
        mounting.addAction('Mount All',lambda checked=False:self.direct_mount(True)).setEnabled(mountable and any(m.fixture is None for m in models))
        mounting.addAction('Mounting Settings',self.configure_mount).setEnabled(mountable and selected)
        mounting.setEnabled(any(a.isEnabled() for a in mounting.actions()))
        menu.addAction('Unlock Positions' if self.workspace.layout_locked else 'Lock Positions',self.toggle_position_lock).setEnabled(bool(models) and not self.busy)
        menu.addSeparator()
        view=submenu('View')
        view.addAction('Fit Selected',self.fit_selected).setEnabled(any(m.visible for m in chosen))
        view.addAction('Fit All',self.fit_all).setEnabled(any(m.visible for m in models))
        action=self.window.findChild(QAction,'maximizeMeshViewAction')
        if action is not None: view.addAction(action)

    def direct_mount(self,all_models):
        if self.busy or self.workspace.layout_locked or not self.workspace.layout_config.confirmed_mm: return
        ids=[m.model_id for m in self.workspace.ordered_models() if m.fixture is None and (all_models or m.model_id in self.workspace.selected_ids)]
        if not ids: return
        self.create_scene()
        try:
            editor=self.setup_panel.mount_editor
            if len(ids)==1 or not hasattr(editor,'specs_for'):
                # Preserve legacy single-mount behavior and shortcut consumers.
                spec=editor.spec()
                if spec.seed is not None and (all_models or len(ids)!=1 or ids[0]!=self.workspace.active_id):
                    spec=replace(spec,seed=None,side='Automatic')
            else:
                models=[m for m in self.workspace.ordered_models() if m.model_id in ids]
                by_model=editor.specs_for(models)
                spec=next(iter(by_model.values())) if len(by_model)==1 else by_model
            self.apply_mount(spec,target_ids=ids)
        except ValueError as exc: QMessageBox.warning(self.window,"Mount",str(exc))

    def toggle_position_lock(self,checked=False):
        if self.busy or not self.workspace.ordered_models(): return
        self.create_scene()
        if self.workspace.layout_locked: self.setup_panel._unlock()
        else:
            self.set_setup_visible(True); self.setup_panel.open_stage(2); self.setup_panel._review()

    def set_representation(self,intent):
        if self.busy or self.workspace.layout_locked: return
        try: self.workspace.set_surface_intent(self.workspace.selected_ids,intent)
        except ValueError as exc: QMessageBox.warning(self.window,'Geometry Type',str(exc))
        self.refresh()

    def manage(self,checked=False):
        if getattr(self.window,'_factory_active',False) and self.sidebars is not None:
            self.sidebars.toggle('left')

    def set_setup_visible(self,visible):
        if self.setup_panel is None: return
        visible=bool(visible and self.workspace.ordered_models())
        if visible and getattr(self.window,'_maximize_mesh_action',None) is not None and self.window._maximize_mesh_action.isChecked():
            self.window._maximize_mesh_action.setChecked(False)
        if self.sidebars is not None: self.sidebars.set_expanded('right',visible)
        else: self.setup_panel.setVisible(visible)
        if visible: self.setup_panel.sync()

    def _open_setup(self,index,seed=None):
        if self.closing or self.busy or self.setup_panel is None or not self.workspace.ordered_models(): return
        self.cancel_mount_pick()
        self.set_setup_visible(True); self.setup_panel.open_stage(index,seed)

    def configure_arrangement(self,checked=False): self._open_setup(0)
    def configure_mount(self,checked=False,seed=None): self._open_setup(1,seed)
    def configure_review(self,checked=False): self._open_setup(2)

    def apply_arrangement(self,config,locked=False,*,force_positions=False):
        if self.busy: raise ValueError('Finish the current operation first')
        self.cancel_mount_pick()
        if force_positions: self.workspace.configure_layout(config,locked,force_positions=True)
        else: self.workspace.configure_layout(config,locked)
        self.refresh(); self.fit_all()

    def apply_mount(self,spec,next_stage=False,*,target_ids=None):
        if self.closing or self.busy: raise ValueError('Finish the current operation first')
        self.cancel_mount_pick()
        ids=tuple(self.workspace.selected_ids if target_ids is None else target_ids)
        if not ids or not set(ids).issubset({m.model_id for m in self.workspace.ordered_models()}):
            raise ValueError('Select valid workpieces')
        if spec=='remove':
            ids=tuple(mid for mid in ids if self.workspace.get(mid).fixture is not None)
            if ids: self.workspace.unmount_models(ids)
            self.refresh(); self.fit_all(); return
        if self.workspace.layout_locked: raise ValueError('Unlock positions before mounting')
        if not self.workspace.layout_config.confirmed_mm:raise ValueError('Normalized millimetre geometry is required before mounting')
        from .layout_ui import MountWorker
        w=MountWorker(self.workspace.ordered_models(),ids,spec,self.workspace.layout_config,self.workspace.revision,self)
        w.mount_selection=tuple(self.workspace.selected_ids) if target_ids is not None else None
        w.c1_ticket=self.workspace.c1.begin("mount")
        self.mount_worker=w; self._mount_result=None; self._mount_error=None; self._mount_next=next_stage
        w.result.connect(self._mount_received)
        w.failed.connect(self._mount_failed); w.finished.connect(self._mount_finished)
        self.refresh()
        if target_ids is not None:
            self.window.statusBar().showMessage(f'Mounting {len(ids)} workpiece(s) in the background…')
        w.start()

    def cancel_setup_operation(self,checked=False):
        w=self.mount_worker or self.validation_worker
        if w is not None:
            w.requestInterruption()
            cancel_mount=getattr(self,'direct_mount_cancel',None)
            if cancel_mount is not None: cancel_mount.setEnabled(False)
            if self.setup_panel is not None: self.setup_panel.sync()

    def _mount_received(self,result):
        if getattr(self, "sender", lambda: None)() not in (None, self.mount_worker): return
        if not self.closing and self.mount_worker is not None and not self.mount_worker.isInterruptionRequested():
            self._mount_result=result

    def _mount_failed(self,message):
        if getattr(self, "sender", lambda: None)() not in (None, self.mount_worker): return
        if not self.closing: self._mount_error=message

    def _mount_finished(self):
        if getattr(self, "sender", lambda: None)() not in (None, self.mount_worker): return
        w=self.mount_worker
        if w is None: return
        cancelled=w.isInterruptionRequested(); result=self._mount_result; error=self._mount_error
        self.mount_worker=None; self._mount_result=None; self._mount_error=None; w.deleteLater()
        direct=getattr(w,'mount_selection',None) is not None
        if self.closing: return
        success=False
        if hasattr(w, 'c1_ticket'):
            current=self.workspace.c1.finish(w.c1_ticket, self.closing, cancelled)
            if not current and not cancelled: error='Workspace changed; mounting result discarded.'
        if not cancelled and result is not None and error is None:
            try:
                from .c2_snapshots import rebind_mount
                if hasattr(w,"c1_ticket"): result=rebind_mount(self.workspace,result)
                selection=getattr(w,'mount_selection',None)
                if selection is None: self.workspace.commit_preview_mounts(result,w.ids,w.revision)
                else: self.workspace.commit_preview_mounts(result,w.ids,w.revision,expected_selection=selection)
                success=True
            except Exception as exc: error=str(exc)
        self.refresh()
        if success: self.fit_all()
        elif error and not cancelled and (direct or (self.setup_panel is not None and not self.setup_panel.isVisible())): QMessageBox.warning(self.window,"Mounting",error)
        if direct:
            self.window.statusBar().showMessage("Mounting applied" if success else "Mounting cancelled" if cancelled else "Mounting failed; previous configuration retained",5000)
        elif self.setup_panel is not None:
            self.setup_panel.mount_completed(success,self._mount_next,'Mounting cancelled; previous configuration retained.' if cancelled else error)

    def pick_mount(self,checked=False):
        if not checked:
            self.cancel_mount_pick(); return
        m=self.workspace.active
        if self.busy or self.workspace.layout_locked or m is None or not m.visible or len(self.workspace.selected_ids)!=1 or not self.workspace.layout_config.confirmed_mm:
            self.cancel_mount_pick(); return
        self.manual_mount_id=m.model_id
        self.scene.mount_target=m.model_id
        self.window.statusBar().showMessage('Left-click an actual triangle on the selected workpiece, or click Pick Contact again to cancel.')

    def cancel_mount_pick(self):
        self.manual_mount_id=None
        if self.scene is not None: self.scene.mount_target=None
        with QSignalBlocker(self.pick_mount_button): self.pick_mount_button.setChecked(False)

    def mount_triangle(self,mid,cell_id):
        if mid!=self.manual_mount_id or self.busy: return
        self.cancel_mount_pick()
        # Queue the panel update until VTK's mouse release event has finished.
        from PySide6.QtCore import QTimer
        QTimer.singleShot(0,lambda: self.configure_mount(seed=cell_id) if self.workspace.active_id==mid and getattr(self.window,'_factory_active',False) else None)

    def toggle_selected_stands(self,checked=False):
        if self.busy: return
        items=[m for m in self.workspace.ordered_models() if m.fixture is not None and m.model_id in self.workspace.selected_ids]
        show=not all(m.fixture_visible for m in items)
        for m in items: m.fixture_visible=show
        self.refresh(); self.fit_all()

    def toggle_stands(self,checked=False):
        if self.scene:
            self.scene.stands_visible=bool(checked); self.refresh(); self.fit_all()

    def toggle_floor(self,checked=False):
        if self.scene:
            self.scene.floor_visible=bool(checked); self.refresh(); self.fit_all()

    def generation_eligibility(self):
        if self.closing or self.busy: return False, 'Factory operation active or closing.'
        from app.robot.robot_profile import get_active_profile
        try: self.workspace.c1.set_profile(get_active_profile())
        except (TypeError,ValueError): return False, 'Invalid robot profile.'
        return self.workspace.generation_eligibility()

    def start_validation(self,checked=False):
        if self.closing or self.busy or not self.workspace.ordered_models() or not self.workspace.layout_locked: return
        self.cancel_mount_pick()
        from .layout_ui import ValidationWorker
        w=ValidationWorker(self.workspace.ordered_models(),self.workspace.layout_config,self.workspace.layout_locked,self.workspace.revision,self)
        self.workspace.invalidate_layout()
        w.c1_ticket=self.workspace.c1.begin("review")
        self._c1_pending_review=None
        self.validation_worker=w
        w.result.connect(self._validation_result); w.finished.connect(self._validation_finished)
        self.refresh(); w.start()

    def _validation_result(self,report):
        if getattr(self, "sender", lambda: None)() not in (None, self.validation_worker): return
        if not self.closing and self.validation_worker is not None and not self.validation_worker.isInterruptionRequested() and report.revision==self.workspace.revision:
            self._c1_pending_review=report

    def _validation_finished(self):
        if getattr(self, "sender", lambda: None)() not in (None, self.validation_worker): return
        w=self.validation_worker
        if w is None: return
        cancelled=w.isInterruptionRequested(); self.validation_worker=None; w.deleteLater()
        if self.validation_dialog is not None:
            self.validation_dialog.hide(); self.validation_dialog.deleteLater(); self.validation_dialog=None
        if self.closing: return
        if hasattr(w, 'c1_ticket'):
            current=self.workspace.c1.finish(w.c1_ticket, self.closing, cancelled)
            report=self._c1_pending_review; self._c1_pending_review=None
            if current and report is not None and report.input_fingerprint==self.workspace.c1.cell:
                self.workspace.layout_report=report
            else: self.workspace.invalidate_layout()
        elif cancelled: self.workspace.invalidate_layout()
        self.refresh()
        if cancelled and self.setup_panel is not None:
            self.setup_panel._show_message('Validation cancelled. Layout remains unchecked.')
        # Results stay in the Review panel. Show Details is explicitly requested.

    def show_validation_report(self,checked=False):
        from PySide6.QtWidgets import (
            QHeaderView,
            QPlainTextEdit,
            QTreeWidget,
            QTreeWidgetItem,
        )

        from .topology_report import finding_code, finding_details, review_groups
        from .validation import topology_fixture_scope
        r=self.workspace.layout_report
        eligible,reason=self.generation_eligibility()
        groups=review_groups(self.workspace.ordered_models(),r)
        sections=[f'Factory geometric review: {r.status.value}',
                  'Geometric checks only. No fixture load, reachability, coating or robot safety qualification.',
                  f'Phase C preview eligibility: {reason}',
                  'Inferred orange closure patches are display-only, not mounting or paintable geometry.']
        dialog=QDialog(self.window); dialog.setWindowTitle('Factory geometric review'); dialog.setStyleSheet(FACTORY_STYLE); dialog.resize(860,620)
        layout=QVBoxLayout(dialog)
        summary=QLabel(f'{r.status.value} — {len(r.findings)} finding(s)\n{reason}\nC2.1: individual paths are geometric previews only.'); summary.setWordWrap(True); layout.addWidget(summary)
        tree=QTreeWidget(); tree.setHeaderLabels(['Workpiece / finding / component','Result']); tree.setUniformRowHeights(True)
        tree.header().setSectionResizeMode(0,QHeaderView.ResizeMode.Stretch); tree.header().setSectionResizeMode(1,QHeaderView.ResizeMode.ResizeToContents)
        layout.addWidget(tree,2)
        details=QPlainTextEdit(); details.setReadOnly(True); layout.addWidget(details,1)
        role=Qt.ItemDataRole.UserRole
        for group in groups:
            topology=group.topology
            label=display_name(self.workspace,self.workspace.get(group.model_id)) if group.model_id else group.name
            local=[label,group.result,f'Declared representation: {group.intent}']
            if group.findings: local.extend(finding_details(f) for f in group.findings)
            else: local.append('No local findings recorded.' if r.status.value!='NOT_CHECKED' else 'No completed review.')
            if topology is not None:
                local.append(topology.details())
                model=self.workspace.get(group.model_id)
                if model.fixture is not None:
                    _,scoped=topology_fixture_scope(model,topology)
                    if scoped: local.append('Local fixture containment: isolated fragments outside all fixture bounds: '+', '.join(str(c.number) for c in scoped)+'. Original surface checks remain active.')
            text='\n\n'.join(local); sections.append(text)
            top=QTreeWidgetItem(tree,[label,group.result]); top.setData(0,role,text)
            if group.findings:
                findings_item=QTreeWidgetItem(top,[f'Findings ({len(group.findings)})','']); findings_item.setData(0,role,'\n\n'.join(finding_details(f) for f in group.findings))
                for finding in group.findings:
                    item=QTreeWidgetItem(findings_item,[finding_code(finding)+' — '+finding.message.split(':',1)[-1].split('.',1)[0][:100],finding.status.value])
                    item.setData(0,role,finding_details(finding))
            if topology is not None:
                ti=QTreeWidgetItem(top,[topology.summary(),topology.representation]); ti.setData(0,role,topology.details())
                for component in topology.components:
                    state='Closed candidate' if component.verified_solid else 'Inferred / unresolved' if component.caps else 'Unresolved'
                    ci=QTreeWidgetItem(ti,[f'Component {component.number} · {component.source_faces:,} faces',state]); ci.setData(0,role,component.summary())
            top.setExpanded(False)
        complete='\n\n'.join(sections)
        tree.currentItemChanged.connect(lambda item,previous:details.setPlainText(str(item.data(0,role) or '') if item else complete))
        if tree.topLevelItemCount(): tree.setCurrentItem(tree.topLevelItem(0))
        else: details.setPlainText(complete)
        buttons=QHBoxLayout(); copy=QPushButton('Copy Report'); copy.clicked.connect(lambda _=False:QApplication.clipboard().setText(complete)); buttons.addWidget(copy)
        buttons.addStretch(1); close=QPushButton('Close'); close.clicked.connect(dialog.accept); buttons.addWidget(close); layout.addLayout(buttons)
        dialog.exec()

    def perform_action(self,action):
        if self.busy or self.closing: return
        from .region_edits import selection_token
        token=selection_token(self.workspace)
        ids=tuple(m.model_id for m in self.workspace.ordered_models() if m.model_id in self.workspace.selected_ids)
        m=self.workspace.active
        if action=='Rename' and m and len(ids)==1:
            dialog=QDialog(self.window); dialog.setWindowTitle('Rename Workpiece'); dialog.setStyleSheet(FACTORY_STYLE)
            layout=QVBoxLayout(dialog); layout.addWidget(QLabel('Name:')); field=QLineEdit(m.name); layout.addWidget(field)
            buttons=QDialogButtonBox(QDialogButtonBox.StandardButton.Ok|QDialogButtonBox.StandardButton.Cancel); layout.addWidget(buttons)
            def apply_name():
                if self.busy or self.closing or selection_token(self.workspace)!=token:
                    QMessageBox.warning(dialog,'Workpiece changed','Reopen the dialog to retry.'); return
                try: self.workspace.rename(m.model_id,field.text())
                except ValueError as exc: QMessageBox.warning(dialog,'Invalid name',str(exc)); return
                dialog.accept()
            buttons.accepted.connect(apply_name); buttons.rejected.connect(dialog.reject); dialog.exec()
            self.refresh(); return
        if action=='Fit Selected': self.fit_selected(); return
        if action=='Show All': self.workspace.show_all()
        elif action=='Hide / Show' and ids: self.workspace.toggle_visibility(ids)
        elif action=='Isolate / Restore':
            if self.workspace.isolated: self.workspace.restore_visibility()
            elif ids: self.workspace.isolate_many(ids)
        elif action=='Remove' and ids:
            if QMessageBox.question(self.window,'Remove Workpieces',f'Remove {len(ids)} selected workpiece(s)?')!=QMessageBox.StandardButton.Yes: return
            if self.busy or self.closing or selection_token(self.workspace)!=token: return
            for mid in ids: self.scene.remove_workpiece(mid); self.workspace.remove(mid)
        else: return
        self.rearrange()
