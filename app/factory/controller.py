"""Factory ribbon, import dialog and GUI-thread workspace controller."""
from pathlib import Path
from PySide6.QtCore import QObject, QSignalBlocker, Qt, QPoint, QSize
from PySide6.QtGui import QAction, QColor, QIcon, QPainter, QPixmap, QPolygon
from PySide6.QtWidgets import (QWidget, QHBoxLayout, QVBoxLayout, QPushButton,
    QComboBox, QLabel, QDialog, QDialogButtonBox, QFormLayout, QSpinBox,
    QDoubleSpinBox, QFileDialog, QMessageBox, QInputDialog, QScrollArea,
    QProgressDialog, QFrame, QAbstractSpinBox, QListWidget, QListWidgetItem, QLineEdit, QAbstractItemView, QMenu, QToolButton, QApplication)
from app.ui.ribbon import _Group, _VSep, _large_btn, _make_icon, _COMBO_CSS, _SPIN_CSS, _row_label, RIBBON_H
from .workspace import Workspace, PaintSettings
from app.ui.ribbon import _BTN_CSS
from .importer import ImportRequest, ImportWorker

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
        self.worker = None
        self.scene = None
        self.errors = []
        self.progress_dialog = None
        self._combo_rows = None
        self.closing = False
        self.defaults = PaintSettings(pitch_mm=window._ribbon.get_spray_width_mm(),
                                      standoff_mm=window._ribbon.get_standoff_mm())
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
        g=group('View')
        self.fit_selected_button=button(g,'Fit Selected','settings',self.fit_selected)
        self.fit_button=button(g,'Fit All','settings',self.fit_all)
        g=group('Path Settings')
        form=QFormLayout(); form.setContentsMargins(0,0,0,0); form.setVerticalSpacing(2); g.add_layout(form)
        self.mode=QComboBox(); self.mode.setStyleSheet(_COMBO_CSS); self.mode.addItems(['Adaptive','Conform','Mesh Flow']); form.addRow(_row_label('Mode'),self.mode)
        self.pitch=QDoubleSpinBox(); self.pitch.setDecimals(1); self.pitch.setRange(0.1,1e7); self.pitch.setSuffix(' mm'); self.pitch.setStyleSheet(_SPIN_CSS); form.addRow(_row_label('Pitch'),self.pitch)
        self.standoff=QDoubleSpinBox(); self.standoff.setDecimals(1); self.standoff.setRange(0,1e7); self.standoff.setSuffix(' mm'); self.standoff.setStyleSheet(_SPIN_CSS); form.addRow(_row_label('Standoff'),self.standoff)
        self.mode.currentTextChanged.connect(lambda value: self._edit_settings('mode',value))
        self.pitch.valueChanged.connect(lambda value: self._edit_settings('pitch_mm',value))
        self.standoff.valueChanged.connect(lambda value: self._edit_settings('standoff_mm',value))
        bar.addWidget(_VSep()); bar.addStretch(1)
        self.container=QWidget()
        self.container_layout=QHBoxLayout(self.container)
        self.container_layout.setContentsMargins(0,0,0,0); self.container_layout.setSpacing(0)
        self.panel=QWidget(); self.panel.setObjectName('FactoryWorkpieceManager')
        self.panel.setFixedWidth(260)
        self.panel.setStyleSheet(FACTORY_STYLE+'#FactoryWorkpieceManager{border-right:1px solid #b0b0b0;}')
        self.container_layout.addWidget(self.panel)
        layout=QVBoxLayout(self.panel); layout.setContentsMargins(6,6,6,6); layout.setSpacing(5)
        self.heading=QLabel('Workpieces'); self.heading.setStyleSheet('font-weight:700;'); layout.addWidget(self.heading)
        self.search=QLineEdit(); self.search.setPlaceholderText('Search workpieces…'); layout.addWidget(self.search)
        self.list=QListWidget(); self.list.setSelectionMode(QAbstractItemView.SelectionMode.ExtendedSelection)
        self.list.setStyleSheet('QListWidget{background:white;color:#222;} QListWidget::item:selected{background:#0078d4;color:white;}')
        layout.addWidget(self.list,1)
        self.counts=QLabel(); layout.addWidget(self.counts)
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
        self.list.viewport().installEventFilter(self)
        self.refresh()

    @property
    def busy(self):
        return self.worker is not None

    def create_scene(self):
        if self.scene is None:
            from .scene import FactoryScene
            self.scene=FactoryScene(self.activate, self.context_menu)
            self.scene.apply_colors(self.window._current_colors)
            self.container_layout.addWidget(self.scene,1)
        return self.scene

    def open_files(self, checked=False):
        if self.busy: return
        paths,_=QFileDialog.getOpenFileNames(self.window,'Select Factory Workpieces','', 'Mesh Files (*.stl *.obj *.step *.stp)')
        self.request_files(paths)

    def request_files(self, paths):
        if self.busy or not paths: return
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
            h.addWidget(QLabel('Quantity')); h.addWidget(quantity); h.addLayout(arrows); h.addWidget(QLabel('Up-axis')); h.addWidget(axis)
            label=QLabel(Path(path).name); label.setToolTip(path); form.addRow(label,row)
            rows.append((path,quantity,axis))
        scroll.setWidget(content); layout.addWidget(scroll)
        layout.addWidget(QLabel('Preview uses source coordinates; physical units are not inferred.'))
        buttons=QDialogButtonBox(QDialogButtonBox.StandardButton.Ok|QDialogButtonBox.StandardButton.Cancel)
        buttons.accepted.connect(dialog.accept); buttons.rejected.connect(dialog.reject); layout.addWidget(buttons)
        dialog.resize(690,min(580,160+50*len(rows)))
        if dialog.exec()!=QDialog.DialogCode.Accepted: return
        requests=[ImportRequest(p,q.value(),a.currentIndex()) for p,q,a in rows]
        self.start_import(requests)

    def start_import(self, requests):
        if self.busy: return
        self.errors=[]
        worker=ImportWorker(requests,self.dependencies,self)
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
        self.window.statusBar().showMessage(message)
        if self.progress_dialog is not None and self.worker is not None and not self.worker.isInterruptionRequested():
            self.progress_dialog.setLabelText(message)

    def _loaded(self, request, geometry):
        if self.closing: return
        added=[]
        try:
            models=self.workspace.make_instances(request.path,geometry,request.quantity,self.defaults)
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
        self.errors.append(f'{path}: {message}')

    def _finished(self):
        if self.closing: return
        worker=self.worker
        if worker is None: return
        self.worker=None; worker.deleteLater()
        if self.progress_dialog is not None:
            self.progress_dialog.hide(); self.progress_dialog.deleteLater(); self.progress_dialog=None
        self.workspace.compact_preview(); self.refresh()
        if self.scene: self.scene.home_and_fit()
        if self.errors:
            QMessageBox.warning(self.window,'Factory import findings','\n'.join(self.errors))

    def cancel(self,checked=False):
        if self.worker:
            self.worker.requestInterruption()
            self.window.statusBar().showMessage('Cancelling after current native loading operation…')

    def shutdown(self):
        self.closing=True
        if self.worker:
            self.worker.requestInterruption(); self.worker.wait()
        if self.progress_dialog is not None: self.progress_dialog.hide()
        if self.scene: self.scene.shutdown()

    def eventFilter(self,obj,event):
        from PySide6.QtCore import QEvent
        if obj is self.list.viewport() and event.type() in (QEvent.Type.MouseButtonPress,QEvent.Type.MouseButtonRelease) and event.button()==Qt.MouseButton.RightButton:
            if event.type()==QEvent.Type.MouseButtonRelease: self._list_menu(event.position().toPoint())
            return True
        return super().eventFilter(obj,event)

    def set_workspace_visible(self,enabled):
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
        menu=make_viewport_menu(self.list); self.context_menu(menu); menu.exec(self.list.viewport().mapToGlobal(pos))

    def _edit_settings(self,key,value):
        if self.busy or len(self.workspace.selected_ids)!=1: return
        m=self.workspace.active
        if m: setattr(m.settings,key,value); m.revision+=1

    def refresh(self):
        models=self.workspace.ordered_models(); m=self.workspace.active
        rows=tuple((x.model_id,x.name,x.visible) for x in models)
        with QSignalBlocker(self.list):
            if rows!=self._combo_rows:
                self.list.clear()
                for mid,name,visible in rows:
                    item=QListWidgetItem(name); item.setData(Qt.ItemDataRole.UserRole,mid)
                    item.setFlags(item.flags()|Qt.ItemFlag.ItemIsUserCheckable)
                    item.setCheckState(Qt.CheckState.Checked if visible else Qt.CheckState.Unchecked)
                    item.setToolTip(name+('' if visible else ' (hidden)')); self.list.addItem(item)
                self._combo_rows=rows
            for i in range(self.list.count()):
                item=self.list.item(i); item.setSelected(item.data(Qt.ItemDataRole.UserRole) in self.workspace.selected_ids)
            self._filter()
        single=m is not None and len(self.workspace.selected_ids)==1
        with QSignalBlocker(self.mode),QSignalBlocker(self.pitch),QSignalBlocker(self.standoff):
            if single:
                self.mode.setCurrentText(m.settings.mode); self.pitch.setValue(m.settings.pitch_mm); self.standoff.setValue(m.settings.standoff_mm)
            else:
                self.mode.setCurrentIndex(-1)
                self.pitch.lineEdit().clear(); self.standoff.lineEdit().clear()
        for control in (self.mode,self.pitch,self.standoff):
            control.setEnabled(single and not self.busy)
            control.setToolTip('Select one workpiece to edit its settings' if not single else '')
        self.list.setEnabled(not self.busy); self.add_button.setEnabled(not self.busy)
        self.fit_button.setEnabled(any(x.visible for x in models))
        self.fit_selected_button.setEnabled(any(x.visible and x.model_id in self.workspace.selected_ids for x in models))
        if self.scene: self.scene.set_active(self.workspace.selected_ids)
        visible=sum(x.visible for x in models)
        self.counts.setText(f'{len(models)} total · {visible} visible · {len(models)-visible} hidden · {len(self.workspace.selected_ids)} selected')
        self.heading.setText(f'Workpieces ({len(models)})')
        self.delete_action.setEnabled(bool(getattr(self.window,'_factory_active',False) and not self.busy and self.workspace.selected_ids))
        if getattr(self.window,'_factory_active',False) and not self.busy:
            self.window.statusBar().showMessage('Factory preview | '+self.counts.text()+' | Generation unavailable')

    def rearrange(self):
        self.workspace.compact_preview(); self.refresh(); self.fit_all()

    def fit_all(self,checked=False):
        if self.scene and any(m.visible for m in self.workspace.ordered_models()): self.scene.fit_all()

    def fit_selected(self,checked=False):
        if self.scene: self.scene.fit_models(self.workspace.selected_ids)

    def context_menu(self,menu):
        menu.addAction('Load Models',self.open_files).setEnabled(not self.busy)
        menu.addSeparator()
        selected=bool(self.workspace.selected_ids) and not self.busy
        for action in ('Rename','Hide / Show','Isolate / Restore','Remove','Fit Selected'):
            enabled=selected
            if action=='Rename': enabled=selected and len(self.workspace.selected_ids)==1
            if action=='Isolate / Restore': enabled=selected or (self.workspace.isolated and not self.busy)
            menu.addAction(action,lambda checked=False,a=action:self.perform_action(a)).setEnabled(enabled)
        menu.addSeparator()

    def manage(self,checked=False):
        if getattr(self.window,'_factory_active',False):
            self.panel_preference=not self.panel_preference
            self.panel.setVisible(self.panel_preference)
            self.manage_button.setChecked(self.panel_preference)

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
