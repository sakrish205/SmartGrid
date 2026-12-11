"""Factory ribbon, import dialog and GUI-thread workspace controller."""
from pathlib import Path
from shiboken6 import isValid
from PySide6.QtCore import QObject, QSignalBlocker, Qt, QPoint, QSize, QSettings
from weakref import WeakValueDictionary
from PySide6.QtGui import QAction, QColor, QIcon, QPainter, QPixmap, QPolygon
from PySide6.QtWidgets import (QWidget, QHBoxLayout, QVBoxLayout, QPushButton,
    QComboBox, QLabel, QDialog, QDialogButtonBox, QFormLayout, QSpinBox, QCheckBox,
    QDoubleSpinBox, QFileDialog, QMessageBox, QInputDialog, QScrollArea,
    QProgressDialog, QFrame, QAbstractSpinBox, QListWidget, QListWidgetItem, QLineEdit, QAbstractItemView, QMenu, QToolButton, QApplication)
from app.ui.ribbon import _Group, _VSep, _large_btn, _make_icon, _COMBO_CSS, _SPIN_CSS, _row_label, RIBBON_H
from .workspace import Workspace
from app.ui.ribbon import _BTN_CSS, _CHK_CSS
from .importer import ImportRequest, ImportWorker
from .units import SOURCE_UNITS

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
        g=group('Global Path Settings')
        from .layout_ui import SpinField
        form=QFormLayout(); form.setContentsMargins(0,0,0,0); form.setVerticalSpacing(2); g.add_layout(form)
        self.mode=QComboBox(); self.mode.setStyleSheet(_COMBO_CSS); self.mode.addItems(['Adaptive','Conform','Mesh Flow']); form.addRow(_row_label('Mode'),self.mode)
        self.pitch=SpinField(self.defaults.pitch_mm,0.1,1e7); form.addRow(_row_label('Pitch'),self.pitch)
        self.standoff=SpinField(self.defaults.standoff_mm,0.,1e7); form.addRow(_row_label('Standoff'),self.standoff)
        self.mode.currentTextChanged.connect(lambda value: self._edit_settings('mode',value))
        self.pitch.spin.valueChanged.connect(lambda value: self._edit_settings('pitch_mm',value))
        self.standoff.spin.valueChanged.connect(lambda value: self._edit_settings('standoff_mm',value))
        bar.addWidget(_VSep()); bar.addStretch(1)
        self.container=QWidget(window.centralWidget())
        self.container_layout=QHBoxLayout(self.container)
        self.container_layout.setContentsMargins(0,0,0,0); self.container_layout.setSpacing(0)
        self.panel=QWidget(self.container); self.panel.setObjectName('FactoryWorkpieceManager')
        self.panel.setFixedWidth(260)
        self.panel.setStyleSheet(FACTORY_STYLE+'#FactoryWorkpieceManager{border-right:1px solid #b0b0b0;}')
        self.container_layout.addWidget(self.panel)
        layout=QVBoxLayout(self.panel); layout.setContentsMargins(6,6,6,6); layout.setSpacing(5)
        self.heading=QLabel('Workpieces'); self.heading.setStyleSheet('font-weight:700;'); layout.addWidget(self.heading)
        self.search=QLineEdit(); self.search.setPlaceholderText('Search workpieces…'); layout.addWidget(self.search)
        self.list=QListWidget(); self.list.setSelectionMode(QAbstractItemView.SelectionMode.ExtendedSelection)
        self.list.setStyleSheet('QListWidget{background:white;color:#222;} QListWidget::item:selected{background:#0078d4;color:white;}')
        layout.addWidget(self.list,1)
        self.counts=QLabel(); self.counts.setWordWrap(True); layout.addWidget(self.counts)
        self.path_status=QLabel(); self.path_status.setWordWrap(True); layout.addWidget(self.path_status)
        self.path_button=QPushButton('Path Settings'); self.path_button.clicked.connect(self.configure_individual_path); layout.addWidget(self.path_button)
        actions=QHBoxLayout(); layout.addLayout(actions)
        for label in ('Show All','Remove'):
            b=QPushButton(label); actions.addWidget(b); b.clicked.connect(lambda checked=False,a=label:self.perform_action(a))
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
        self.refresh()

    @property
    def busy(self):
        return self.worker is not None or self.validation_worker is not None or self.mount_worker is not None

    def create_scene(self):
        if self.scene is None:
            from .scene import FactoryScene
            self.scene=FactoryScene(self.activate, self.context_menu, mount_pick=self.mount_triangle, parent=self.container)
            self.scene.apply_colors(self.window._current_colors)
            self.container_layout.addWidget(self.scene,1)
            from .layout_ui import FactorySetupPanel
            self.setup_panel=FactorySetupPanel(self,FACTORY_STYLE)
            self.container_layout.addWidget(self.setup_panel)
            self.setup_panel.hide()
        return self.scene

    def configure_factory_settings(self, checked=False):
        if self.busy or self.closing: return
        dialog=QDialog(self.window); dialog.setWindowTitle('Factory Mode Settings'); dialog.setStyleSheet(FACTORY_STYLE)
        layout=QVBoxLayout(dialog)
        repair=QCheckBox('Automatic Mesh Repair'); repair.setChecked(self.automatic_mesh_repair)
        layout.addWidget(repair)
        note=QLabel('Analyze mesh topology on import. Display exact-coordinate repairs and orange inferred closure patches when available. Orange patches are display-only; original source and paintable triangles are retained. Open or ambiguous components remain unresolved. Applies to subsequent imports.')
        note.setWordWrap(True); layout.addWidget(note)
        buttons=QDialogButtonBox(QDialogButtonBox.StandardButton.Ok|QDialogButtonBox.StandardButton.Cancel)
        buttons.accepted.connect(dialog.accept); buttons.rejected.connect(dialog.reject); layout.addWidget(buttons)
        if dialog.exec()==QDialog.DialogCode.Accepted:
            self.automatic_mesh_repair=repair.isChecked()
            self._factory_settings.setValue('automatic_mesh_repair',self.automatic_mesh_repair)
            self._factory_settings.sync()

    def open_files(self, checked=False):
        if self.busy: return
        if self.workspace.layout_locked:
            QMessageBox.information(self.window,'Factory arrangement','Unlock positions in Factory Setup before loading more models.'); return
        paths,_=QFileDialog.getOpenFileNames(self.window,'Select Factory Workpieces','', 'Mesh Files (*.stl *.obj *.step *.stp)')
        self.request_files(paths)

    def request_files(self, paths):
        if self.busy or not paths: return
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
            unit=QComboBox()
            if Path(path).suffix.lower() in ('.step','.stp'):
                unit.addItem('STEP (embedded)','STEP'); unit.setEnabled(False)
                unit.setToolTip('CAD units are converted to mm by the STEP importer.')
            else:
                for name in SOURCE_UNITS: unit.addItem(name,name)
                unit.setToolTip('Select the units of the file coordinates, not the desired display unit.')
            h.addWidget(QLabel('Quantity')); h.addWidget(quantity); h.addLayout(arrows)
            h.addWidget(QLabel('Source unit')); h.addWidget(unit); h.addWidget(QLabel('Up-axis')); h.addWidget(axis)
            label=QLabel(Path(path).name); label.setToolTip(path); label.setWordWrap(True); form.addRow(label,row)
            rows.append((path,quantity,axis,unit))
        scroll.setWidget(content); layout.addWidget(scroll)
        units_note=QLabel('Check the source units before importing. Factory dimensions are stored in mm.'); units_note.setWordWrap(True); layout.addWidget(units_note)
        buttons=QDialogButtonBox(QDialogButtonBox.StandardButton.Ok|QDialogButtonBox.StandardButton.Cancel)
        buttons.accepted.connect(dialog.accept); buttons.rejected.connect(dialog.reject); layout.addWidget(buttons)
        dialog.resize(880,min(580,160+50*len(rows)))
        if dialog.exec()!=QDialog.DialogCode.Accepted: return
        requests=[ImportRequest(p,q.value(),a.currentIndex(),u.currentData()) for p,q,a,u in rows]
        self.start_import(requests)

    def start_import(self, requests):
        if self.busy or self.workspace.layout_locked: return
        self.errors=[]
        worker=ImportWorker(requests,self.dependencies,self,repair=self.automatic_mesh_repair,cache=self._import_cache)
        self.worker=worker
        worker.loaded.connect(self._loaded)
        worker.failed.connect(self._failed)
        progress=QProgressDialog('Preparing workpieces…','Cancel',0,0,self.window)
        progress.setWindowTitle('Import Factory Workpieces'); progress.setStyleSheet(FACTORY_STYLE)
        progress.setWindowModality(Qt.WindowModality.WindowModal)
        progress.setAutoClose(False); progress.setAutoReset(False); progress.setMinimumDuration(0)
        progress.canceled.connect(self.cancel); self.progress_dialog=progress
        worker.progress.connect(self._progress)
        progress.show()
        worker.finished.connect(self._finished)
        self.refresh(); worker.start()

    def _progress(self, message):
        if getattr(self, "sender", lambda: None)() not in (None, self.worker): return
        self.window.statusBar().showMessage(message)
        if self.progress_dialog is not None and self.worker is not None and not self.worker.isInterruptionRequested():
            self.progress_dialog.setLabelText(message)

    def _loaded(self, request, geometry):
        if getattr(self, "sender", lambda: None)() not in (None, self.worker): return
        if self.closing or self.worker is None or self.worker.isInterruptionRequested(): return
        added=[]
        try:
            models=self.workspace.make_instances(request.path,geometry,request.quantity,self.defaults,source_unit=request.source_unit)
            for model in models:
                self.workspace.add(model)
                try: self.scene.add_workpiece(model)
                except Exception:
                    self.workspace.remove(model.model_id); raise
                added.append(model.model_id)
        except Exception as exc:
            for mid in reversed(added):
                self.scene.remove_workpiece(mid); self.workspace.remove(mid)
            self._failed(request.path,str(exc))
        else:
            try: self.window._recent_models_menu.record(request.path)
            except Exception: pass
        self.refresh()

    def _failed(self,path,message):
        if getattr(self, "sender", lambda: None)() not in (None, self.worker): return
        self.errors.append(f'{path}: {message}')

    def _finished(self):
        if getattr(self, "sender", lambda: None)() not in (None, self.worker): return
        if self.closing: return
        worker=self.worker
        if worker is None: return
        self.worker=None; worker.deleteLater()
        if self.progress_dialog is not None:
            self.progress_dialog.hide(); self.progress_dialog.deleteLater(); self.progress_dialog=None
        self.workspace.arrange_preview(); self.refresh()
        if self.scene: self.scene.home_and_fit()
        if self.errors:
            QMessageBox.warning(self.window,'Factory import findings','\n'.join(self.errors))

    def cancel(self,checked=False):
        if self.worker:
            self.worker.requestInterruption()
            self.window.statusBar().showMessage('Cancelling after current native loading operation…')

    def shutdown(self):
        if self.closing: return
        self.closing=True
        viewport, self._list_viewport = self._list_viewport, None
        if viewport is not None and isValid(viewport):
            viewport.removeEventFilter(self)
        if self.worker:
            self.worker.requestInterruption(); self.worker.wait()
        if self.validation_worker:
            self.validation_worker.requestInterruption(); self.validation_worker.wait()
        if getattr(self, "mount_worker", None):
            self.mount_worker.requestInterruption(); self.mount_worker.wait()
        if self.validation_dialog is not None: self.validation_dialog.hide()
        if self.progress_dialog is not None: self.progress_dialog.hide()
        if self.scene: self.scene.shutdown()

    def eventFilter(self,obj,event):
        if self.closing or not isValid(self.list):
            return False
        from PySide6.QtCore import QEvent
        if obj is self._list_viewport and event.type() in (QEvent.Type.MouseButtonPress,QEvent.Type.MouseButtonRelease) and event.button()==Qt.MouseButton.RightButton:
            if event.type()==QEvent.Type.MouseButtonRelease: self._list_menu(event.position().toPoint())
            return True
        return super().eventFilter(obj,event)

    def set_workspace_visible(self,enabled):
        if not enabled: self.cancel_mount_pick()
        self.panel.setVisible(bool(enabled and self.panel_preference))
        self.delete_action.setEnabled(bool(enabled and not self.busy and self.workspace.selected_ids))

    def delete_selected(self,checked=False):
        if not getattr(self.window,'_factory_active',False) or self.busy:
            return
        focus=QApplication.focusWidget()
        if isinstance(focus,(QLineEdit,QAbstractSpinBox,QComboBox)) or (focus and any(w.isAncestorOf(focus) for w in (self.pitch,self.standoff,self.mode,self.search))):
            return
        self.perform_action('Remove')

    def activate(self,mid,extend=False):
        if self.busy: return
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
        menu.addAction('Path Settings',self.configure_individual_path).setEnabled(bool(self.workspace.selected_ids) and not self.busy)
        menu.exec(self.list.viewport().mapToGlobal(pos))

    def _edit_settings(self,key,value):
        if self.busy: return
        self.workspace.set_global_path(**{key:value}); self.refresh()

    def configure_individual_path(self,checked=False):
        if self.busy or not self.workspace.selected_ids: return
        from .layout_ui import individual_path_dialog
        ids=tuple(self.workspace.selected_ids)
        result=individual_path_dialog(self.window,self.workspace,FACTORY_STYLE)
        if result is None: return
        individual,values=result
        try: self.workspace.set_individual_path(ids,individual,values if individual else None)
        except ValueError as exc: QMessageBox.warning(self.window,'Path settings not applied',str(exc))
        self.refresh()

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
                topology=getattr(model.geometry,'topology_report',None)
                topology_text=(topology.summary()+f'\nRepresentation: {topology.representation} · intent {model.surface_intent}' if topology is not None else 'Topology: not analyzed')
                item.setText(model.name+(' [Individual]' if model.individual_path else '')+(' · '+topology.status if topology is not None else ''))
                item.setToolTip(f'{model.name}\n{kind} · {model.settings.mode}\nPitch {model.settings.pitch_mm:g} mm · Standoff {model.settings.standoff_mm:g} mm\nSource units: {unit}\n{topology_text}'+('' if model.visible else '\nHidden'))
            self._filter()
        single=m is not None and len(self.workspace.selected_ids)==1
        with QSignalBlocker(self.mode),QSignalBlocker(self.pitch.spin),QSignalBlocker(self.standoff.spin):
            self.mode.setCurrentText(self.defaults.mode); self.pitch.setValue(self.defaults.pitch_mm); self.standoff.setValue(self.defaults.standoff_mm)
        for control in (self.mode,self.pitch,self.standoff):
            control.setEnabled(not self.busy)
            control.setToolTip('Applies to all workpieces using global settings, including future imports.')
        overrides=sum(x.individual_path for x in models)
        self.path_status.setText(f'{len(models)-overrides} global · {overrides} individual')
        self.path_button.setEnabled(bool(self.workspace.selected_ids) and not self.busy)
        self.list.setEnabled(not self.busy); self.add_button.setEnabled(not self.busy and not self.workspace.layout_locked)
        self.arrange_button.setEnabled(bool(models) and not self.busy)
        can_mount=bool(self.workspace.selected_ids) and self.workspace.layout_config.confirmed_mm and not self.workspace.layout_locked and not self.busy
        self.pick_mount_button.setEnabled(can_mount and single and m.visible)
        self.stands_button.setEnabled(bool(models) and not self.busy)
        self.floor_button.setEnabled(bool(models) and not self.busy)
        if self.manual_mount_id is not None and (not can_mount or not single or m.model_id!=self.manual_mount_id or not m.visible): self.cancel_mount_pick()
        self.fit_button.setEnabled(any(x.visible for x in models))
        self.fit_selected_button.setEnabled(any(x.visible and x.model_id in self.workspace.selected_ids for x in models))
        if self.scene: self.scene.set_active(self.workspace.selected_ids)
        visible=sum(x.visible for x in models)
        self.counts.setText(f'{len(models)} total · {visible} visible · {len(models)-visible} hidden · {len(self.workspace.selected_ids)} selected')
        self.heading.setText(f'Workpieces ({len(models)})')
        if self.setup_panel is not None:
            self.setup_panel.sync()
            if not models and not self.busy: self.set_setup_visible(False)
        self.delete_action.setEnabled(bool(getattr(self.window,'_factory_active',False) and not self.busy and self.workspace.selected_ids))
        if getattr(self.window,'_factory_active',False) and not self.busy:
            plan=self.workspace.layout_plan
            grid=f' | {plan.rows} rows × {plan.columns} columns' if plan is not None else ''
            state='Locked' if self.workspace.layout_locked else 'Preview'
            status=self.workspace.layout_report.status.value
            eligible,_=self.generation_eligibility()
            preview='Phase C preview eligible; generation unavailable' if eligible else 'Preview not eligible'
            self.window.statusBar().showMessage(f'Factory {state} | '+self.counts.text()+grid+f' | {status} | {preview} (C1)')

    def rearrange(self):
        self.workspace.arrange_preview(); self.refresh(); self.fit_all()

    def fit_all(self,checked=False):
        if not self.closing and self.scene and any(m.visible for m in self.workspace.ordered_models()): self.scene.fit_all()

    def fit_selected(self,checked=False):
        if not self.closing and self.scene: self.scene.fit_models(self.workspace.selected_ids)

    def context_menu(self,menu):
        menu.addAction('Load Models',self.open_files).setEnabled(not self.busy and not self.workspace.layout_locked)
        menu.addSeparator()
        selected=bool(self.workspace.selected_ids) and not self.busy
        for action in ('Rename','Hide / Show','Isolate / Restore','Remove','Fit Selected'):
            enabled=selected
            if action=='Rename': enabled=selected and len(self.workspace.selected_ids)==1
            if action=='Isolate / Restore': enabled=selected or (self.workspace.isolated and not self.busy)
            menu.addAction(action,lambda checked=False,a=action:self.perform_action(a)).setEnabled(enabled)
        menu.addSeparator()
        representation=menu.addMenu('Model representation')
        representation.setEnabled(selected and not self.workspace.layout_locked)
        for label,intent in (('Automatic analysis','AUTO'),('Open surface (declared)','OPEN_SURFACE'),('Solid (declared)','SOLID')):
            representation.addAction(label,lambda checked=False,value=intent:self.set_representation(value))
        menu.addAction('Arrange',self.configure_arrangement).setEnabled(bool(self.workspace.ordered_models()) and not self.busy)
        menu.addAction('Mount',self.configure_mount).setEnabled(selected and self.workspace.layout_config.confirmed_mm)
        menu.addAction('Review',self.configure_review).setEnabled(bool(self.workspace.ordered_models()) and not self.busy)
        menu.addAction('Show / Hide Stand',self.toggle_selected_stands).setEnabled(selected and any(m.fixture is not None and m.model_id in self.workspace.selected_ids for m in self.workspace.ordered_models()))
        menu.addSeparator()

    def set_representation(self,intent):
        if self.busy or self.workspace.layout_locked: return
        try: self.workspace.set_surface_intent(self.workspace.selected_ids,intent)
        except ValueError as exc: QMessageBox.warning(self.window,'Model representation',str(exc))
        self.refresh()

    def manage(self,checked=False):
        if getattr(self.window,'_factory_active',False):
            self.panel_preference=not self.panel_preference
            self.panel.setVisible(self.panel_preference)
            self.manage_button.setChecked(self.panel_preference)

    def set_setup_visible(self,visible):
        if self.setup_panel is None: return
        visible=bool(visible and self.workspace.ordered_models())
        changed=self.setup_panel.isHidden()==visible
        self.setup_panel.setVisible(visible)
        with QSignalBlocker(self.arrange_button): self.arrange_button.setChecked(visible)
        if visible: self.setup_panel.sync()
        if changed:
            from PySide6.QtCore import QTimer
            QTimer.singleShot(0,self.fit_all)

    def _open_setup(self,index,seed=None):
        if self.closing or self.busy or self.setup_panel is None or not self.workspace.ordered_models(): return
        self.cancel_mount_pick()
        self.set_setup_visible(True); self.setup_panel.open_stage(index,seed)

    def configure_arrangement(self,checked=False): self._open_setup(0)
    def configure_mount(self,checked=False,seed=None): self._open_setup(1,seed)
    def configure_review(self,checked=False): self._open_setup(2)

    def apply_arrangement(self,config,locked=False):
        if self.busy: raise ValueError('Finish the current operation first')
        self.cancel_mount_pick()
        self.workspace.configure_layout(config,locked)
        self.refresh(); self.fit_all()

    def apply_mount(self,spec,next_stage=False):
        if self.closing or self.busy: raise ValueError('Finish the current operation first')
        self.cancel_mount_pick()
        ids=tuple(self.workspace.selected_ids)
        if spec=='remove':
            ids=tuple(mid for mid in ids if self.workspace.get(mid).fixture is not None)
            if ids: self.workspace.unmount_models(ids)
            self.refresh(); self.fit_all(); return
        if self.workspace.layout_locked: raise ValueError('Unlock positions before mounting')
        from .layout_ui import MountWorker
        w=MountWorker(self.workspace.ordered_models(),ids,spec,self.workspace.layout_config,self.workspace.revision,self)
        w.c1_ticket=self.workspace.c1.begin("mount")
        self.mount_worker=w; self._mount_result=None; self._mount_error=None; self._mount_next=next_stage
        w.result.connect(self._mount_received)
        w.failed.connect(self._mount_failed); w.finished.connect(self._mount_finished)
        self.refresh(); w.start()

    def cancel_setup_operation(self,checked=False):
        w=self.mount_worker or self.validation_worker
        if w is not None:
            w.requestInterruption()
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
        if self.closing: return
        success=False
        if hasattr(w, 'c1_ticket'):
            current=self.workspace.c1.finish(w.c1_ticket, self.closing, cancelled)
            if not current and not cancelled: error='Workspace changed; mounting result discarded.'
        if not cancelled and result is not None and error is None:
            try:
                self.workspace.commit_preview_mounts(result,w.ids,w.revision); success=True
            except Exception as exc: error=str(exc)
        self.refresh()
        if success: self.fit_all()
        if self.setup_panel is not None:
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
        panel=self.setup_panel
        if panel is not None and (panel._arrange_dirty or panel._mount_dirty):
            return False, 'Apply or reset pending edits.'
        from app.robot.robot_profile import get_active_profile
        try: self.workspace.c1.set_profile(get_active_profile())
        except (TypeError,ValueError): return False, 'Invalid robot profile.'
        return self.workspace.generation_eligibility()

    def start_validation(self,checked=False):
        if self.closing or self.busy or not self.workspace.ordered_models() or not self.workspace.layout_locked: return
        if self.setup_panel is not None and (self.setup_panel._arrange_dirty or self.setup_panel._mount_dirty): return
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
        from PySide6.QtWidgets import QTreeWidget,QTreeWidgetItem,QPlainTextEdit,QHeaderView
        from .topology_report import finding_details,finding_code,review_groups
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
        summary=QLabel(f'{r.status.value} — {len(r.findings)} finding(s)\n{reason}\nC1: path generation is not implemented here.'); summary.setWordWrap(True); layout.addWidget(summary)
        tree=QTreeWidget(); tree.setHeaderLabels(['Workpiece / finding / component','Result']); tree.setUniformRowHeights(True)
        tree.header().setSectionResizeMode(0,QHeaderView.ResizeMode.Stretch); tree.header().setSectionResizeMode(1,QHeaderView.ResizeMode.ResizeToContents)
        layout.addWidget(tree,2)
        details=QPlainTextEdit(); details.setReadOnly(True); layout.addWidget(details,1)
        role=Qt.ItemDataRole.UserRole
        for group in groups:
            topology=group.topology
            local=[group.name,group.result,f'Declared representation: {group.intent}']
            if group.findings: local.extend(finding_details(f) for f in group.findings)
            else: local.append('No local findings recorded.' if r.status.value!='NOT_CHECKED' else 'No completed review.')
            if topology is not None:
                local.append(topology.details())
                model=self.workspace.get(group.model_id)
                if model.fixture is not None:
                    _,scoped=topology_fixture_scope(model,topology)
                    if scoped: local.append('Local fixture containment: isolated fragments outside all fixture bounds: '+', '.join(str(c.number) for c in scoped)+'. Original surface checks remain active.')
            text='\n\n'.join(local); sections.append(text)
            top=QTreeWidgetItem(tree,[group.name,group.result]); top.setData(0,role,text)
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
        if self.busy: return
        ids=tuple(m.model_id for m in self.workspace.ordered_models() if m.model_id in self.workspace.selected_ids)
        m=self.workspace.active
        if action=='Rename' and m and len(ids)==1:
            name,ok=QInputDialog.getText(self.window,'Rename Workpiece','Name:',text=m.name)
            if ok:
                try: self.workspace.rename(m.model_id,name)
                except ValueError as exc: QMessageBox.warning(self.window,'Invalid name',str(exc))
            self.refresh(); return
        if action=='Fit Selected': self.fit_selected(); return
        if action=='Show All': self.workspace.show_all()
        elif action=='Hide / Show' and ids: self.workspace.toggle_visibility(ids)
        elif action=='Isolate / Restore':
            if self.workspace.isolated: self.workspace.restore_visibility()
            elif ids: self.workspace.isolate_many(ids)
        elif action=='Remove' and ids:
            if QMessageBox.question(self.window,'Remove Workpieces',f'Remove {len(ids)} selected workpiece(s)?')!=QMessageBox.StandardButton.Yes: return
            for mid in ids: self.scene.remove_workpiece(mid); self.workspace.remove(mid)
        else: return
        self.rearrange()
