"""Compact preview panel owned by the active viewport."""
from time import perf_counter

from PySide6.QtCore import (
    QEasingCurve,
    QEvent,
    QObject,
    QPropertyAnimation,
    QSignalBlocker,
    Qt,
    QTimer,
)
from PySide6.QtWidgets import (
    QAbstractSpinBox,
    QApplication,
    QCheckBox,
    QComboBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QSizePolicy,
    QSlider,
    QTextEdit,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from .adapters import capture, context
from .visibility import Visibility


class Panel(QWidget):
    def __init__(self,window,view):
        super().__init__(view); self.window=window; self.view=view; self.actors=None; self.timeline=None; self.token=None; self.elapsed=0.; self.anchor=0.; self.base=0.; self.playing=False; self.started=False; self.visibility=Visibility(view,window)
        self.timer=QTimer(self); self.timer.setInterval(33); self.timer.timeout.connect(self.tick)
        layout=QVBoxLayout(self); layout.setContentsMargins(5,3,5,3); layout.setSpacing(2)
        self.arrow=QToolButton(); self.arrow.setArrowType(Qt.ArrowType.DownArrow); self.arrow.clicked.connect(self.toggle_panel)
        arrow_row=QHBoxLayout(); arrow_row.addStretch(1); self.arrow.setFixedWidth(28); arrow_row.addWidget(self.arrow); arrow_row.addStretch(1); layout.addLayout(arrow_row)
        self.controls=QWidget(self); self.controls.setStyleSheet("QPushButton { min-width: 0px; padding: 4px 8px; } QComboBox { min-width: 0px; padding: 3px 6px; }"); layout.addWidget(self.controls); layout=QVBoxLayout(self.controls); layout.setContentsMargins(0,0,0,0); layout.setSpacing(2)
        self.transition=QPropertyAnimation(self.controls,b'maximumHeight',self); self.transition.setDuration(220); self.transition.setEasingCurve(QEasingCurve.Type.InOutCubic); self.transition.finished.connect(self.transition_done)
        self.expanded=True; self.video=None; self.closing_panel=False
        self.worker=None; self.prepared=None; self.pending_token=None; self.after_prepare=None; self.request_serial=0; self.activated=False
        row=QHBoxLayout(); layout.addLayout(row)
        self.scope=QComboBox(); self.scope.addItems(['Selected','All']); self.scope.setCurrentText('All'); self.scope.setVisible(window._factory_active); self.scope.setSizePolicy(QSizePolicy.Policy.Fixed,QSizePolicy.Policy.Fixed); self.scope.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToContents); row.addWidget(self.scope)
        for text,slot in [('Play / Pause',self.toggle),('Stop',self.stop),('Restart',self.restart),('Close',self.close_preview),('Export Video',self.export_video)]:
            b=QPushButton(text); b.clicked.connect(slot); b.setSizePolicy(QSizePolicy.Policy.Fixed,QSizePolicy.Policy.Fixed); b.setStyleSheet("min-width: 0px; padding: 4px 8px;"); b.setFixedWidth(max(55,b.fontMetrics().horizontalAdvance(text)+26)); row.addWidget(b)
        self.speed=QComboBox(); self.speed.addItems(['0.25','0.5','1','2','4']); self.speed.setCurrentText('1'); self.speed.setSizePolicy(QSizePolicy.Policy.Fixed,QSizePolicy.Policy.Fixed); self.speed.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToContents); row.addWidget(self.speed)
        self.cancel_button=QPushButton("Cancel"); self.cancel_button.setSizePolicy(QSizePolicy.Policy.Fixed,QSizePolicy.Policy.Fixed); self.cancel_button.clicked.connect(self.stop); self.cancel_button.hide(); row.addWidget(self.cancel_button)
        self.prep_progress=QProgressBar(); self.prep_progress.setRange(0,0); self.prep_progress.setMaximumWidth(110); self.prep_progress.hide(); row.addWidget(self.prep_progress)
        for control, minimum in ((self.scope,85),(self.speed,60),(self.cancel_button,65)):
            control.setStyleSheet("min-width: 0px; padding: 3px 6px;"); control.setFixedWidth(max(minimum,control.fontMetrics().horizontalAdvance('Selected' if control is self.scope else 'Cancel' if control is self.cancel_button else '0.25')+28))
        self.speed.currentTextChanged.connect(self.rate_changed); self.multiplier=1.
        row.addStretch(1)
        status=QHBoxLayout(); layout.addLayout(status)
        self.label=QLabel('Geometric preview'); self.label.setWordWrap(False)
        self.label.setSizePolicy(QSizePolicy.Policy.Ignored,QSizePolicy.Policy.Fixed); status.addWidget(self.label,1)
        self.details=QPushButton('Warnings'); self.details.clicked.connect(self.show_details); self.details.hide(); status.addWidget(self.details)
        self.warning_details=''
        self.seekbar=QSlider(Qt.Orientation.Horizontal); self.seekbar.setRange(0,10000); layout.addWidget(self.seekbar); self.seekbar.valueChanged.connect(self.seek)
        row=QHBoxLayout(); layout.addLayout(row)
        self.spray=QCheckBox('Spray'); self.path=QCheckBox('Path'); self.loop=QCheckBox('Loop'); self.arrows=QCheckBox('Arrows')
        for b in (self.spray,self.path,self.arrows,self.loop): row.addWidget(b); b.setChecked(b is not self.loop)
        for b in (self.spray,self.path,self.arrows): b.toggled.connect(self.redraw)
        self.scope.currentTextChanged.connect(self.invalidate)
        self.view.layout().addWidget(self)
        self.guard=QTimer(self); self.guard.setInterval(150); self.guard.timeout.connect(self.check_idle); self.guard.start(); self.expanded=False; self.controls.hide(); self.controls.setMaximumHeight(0); self.arrow.setArrowType(Qt.ArrowType.UpArrow); self.show()

    def show_details(self,*_):
        if self.warning_details:
            dialog=QMessageBox(self); dialog.setWindowTitle('Animation warnings')
            dialog.setTextFormat(Qt.TextFormat.PlainText)
            dialog.setText('Geometric visualization only'); dialog.setDetailedText(self.warning_details); dialog.exec()

    def toggle_panel(self):
        if not self.expanded: self.activated=True
        self.set_expanded(not self.expanded)

    def set_expanded(self, value):
        self.transition.stop(); self.expanded=bool(value)
        self.arrow.setArrowType(Qt.ArrowType.DownArrow if value else Qt.ArrowType.UpArrow)
        self.controls.show(); self.transition.setStartValue(self.controls.height())
        self.transition.setEndValue(self.controls.sizeHint().height() if value else 0); self.transition.start()

    def transition_done(self):
        if self.expanded: self.controls.setMaximumHeight(16777215)
        else:
            self.controls.hide()
            if self.closing_panel: self.closing_panel=False

    def export_video(self,*_):
        from .video import start_export
        start_export(self)

    def check_idle(self):
        if self.video is not None: return
        if self.worker is not None and self.pending_token is not None and not self.token_current(self.pending_token): self.invalidate()
        if self.prepared is not None and not self.token_current(self.prepared[0]): self.prepared=None
        if self.timeline is not None and not self.current():
            self.invalidate()
            if not self.view._closing: self.view.plotter.render()
        elif self.started and self.timeline is not None and not self.playing:
            try: self.redraw(validated=True)
            except Exception as exc: self.invalidate(); self.label.setText(str(exc))

    def token_current(self, token):
        try:
            view,current_token,_=context(self.window,self.scope.currentText())
            return view is self.view and token==current_token
        except Exception: return False

    def prepare(self, callback=None):
        from .preparation import snapshot
        from .worker import PreparationWorker
        if self.worker is not None: return
        if self.prepared is not None and self.token_current(self.prepared[0]):
            self.publish(self.prepared[0],self.prepared[1]);
            if callback: callback()
            return
        self.invalidate()
        view,token,request=snapshot(self.window,self.scope.currentText())
        if view is not self.view: raise ValueError('Workspace changed')
        self.pending_token=token; self.after_prepare=callback
        self.worker=PreparationWorker(request,self.window)
        self.worker.progress.connect(self.preparation_progress)
        self.worker.outcome.connect(self.preparation_outcome)
        self.worker.finished.connect(self.preparation_finished)
        workers=getattr(self.window,'_animation_workers',None)
        if workers is None: workers=[]; self.window._animation_workers=workers
        workers.append(self.worker)
        self.cancel_button.show(); self.prep_progress.show(); self.label.setText('Preparing animation…'); self.worker.start()

    def preparation_progress(self,text):
        if self.pending_token is not None: self.label.setText(text)

    def preparation_outcome(self,outcome):
        # Keep result until QThread has finished, so callbacks may safely start another operation.
        self.worker_result=outcome

    def preparation_finished(self):
        worker=self.worker; self.worker=None
        if worker in self.window._animation_workers: self.window._animation_workers.remove(worker)
        worker.deleteLater(); self.cancel_button.hide(); self.prep_progress.hide()
        token=self.pending_token; callback=self.after_prepare
        self.pending_token=None; self.after_prepare=None
        result,error=getattr(self,'worker_result',(None,None)); self.worker_result=(None,None)
        if token is None or not self.activated or not self.token_current(token): return
        if error: self.label.setText(error); return
        if result is None: self.label.setText('Preparation cancelled'); return
        try:
            self.publish(token,result)
            if callback: callback()
        except Exception as exc: self.invalidate(); self.label.setText(str(exc))

    def publish(self,token,result):
        from .actors import Actors
        timeline,profile,events,notes,seconds=result
        self.token=token; self.timeline=timeline; self.prepared=(token,result)
        self.actors=Actors(self.view,timeline,profile)
        notes=list(notes)
        for owner,mesh,transform,ids,hits in events:
            try: self.actors.surface(owner,mesh,transform,ids,hits)
            except Exception as exc: notes.append(str(exc))
        self.note=' | Surface preview: '+ '; '.join(dict.fromkeys(notes)) if notes else ''
        self.elapsed=0.; self.started=False; self.redraw()
        print(f'Animation preparation: {seconds:.3f}s',flush=True)

    def current(self):
        try:
            view,token,_=context(self.window,self.scope.currentText()); return view is self.view and token==self.token
        except Exception: return False

    def toggle(self,*_):
        try:
            if self.playing: self.tick(); self.timer.stop(); self.playing=False; return
            if self.worker is not None or self.video is not None: return
            if self.timeline is None: self.prepare(self.toggle); return
            if not self.current(): self.invalidate(); return
            if self.elapsed>=self.timeline.total:
                if self.timeline.warning:
                    self.redraw(); return
                self.elapsed=0.
            self.started=True; self.anchor=perf_counter(); self.base=self.elapsed; self.playing=True; self.timer.start(); self.redraw()
        except Exception as exc: self.invalidate(); self.label.setText(str(exc))

    def tick(self):
        try:
            if not self.current(): self.invalidate(); return
            self.elapsed=min(self.timeline.total,self.base+(perf_counter()-self.anchor)*self.multiplier)
            if self.elapsed>=self.timeline.total:
                if self.loop.isChecked() and not self.timeline.warning: self.elapsed=0.; self.base=0.; self.anchor=perf_counter()
                else: self.timer.stop(); self.playing=False
            self.redraw(validated=True)
        except Exception as exc: self.invalidate(); self.label.setText(str(exc))

    def redraw(self,*_,validated=False):
        if self.timeline is None or self.actors is None: return
        if not validated and not self.current(): self.invalidate(); return
        if self.started: self.visibility.sync(self.arrows.isChecked())
        f=self.timeline.sample(self.elapsed)
        self.actors.update(f,self.elapsed,self.spray.isChecked(),self.path.isChecked(),True,self.started,self.started,self.arrows.isChecked() and not self.visibility.has_visible_arrows())
        with QSignalBlocker(self.seekbar): self.seekbar.setValue(round(10000*self.elapsed/self.timeline.total))
        warning=('Stopped: ' if self.elapsed>=self.timeline.total else 'Preview limited: ')+self.timeline.warning if self.timeline.warning else ''
        messages=[warning,*self.note.strip(' |').split('; '),*self.timeline.notice.split(' | ')]
        self.warning_details='\n'.join(dict.fromkeys(x for x in messages if x))
        self.details.setVisible(bool(self.warning_details))
        status=f'{self.elapsed:.1f} / {self.timeline.total:.1f} s | Spray {"ON" if f[-1] and self.started else "OFF"} | {self.timeline.pass_summary}'
        if self.timeline.warning: status+=' | Preview limited'
        self.label.setText(status); self.label.setToolTip(status+'\n'+self.warning_details)

    def seek(self,value):
        if self.timeline is None: return
        self.elapsed=self.timeline.total*value/10000; self.started=True; self.base=self.elapsed; self.anchor=perf_counter(); self.redraw()

    def rate_changed(self,value):
        if self.playing: self.tick()
        self.multiplier=float(value); self.base=self.elapsed; self.anchor=perf_counter()

    def stop(self,*_):
        cached=self.prepared
        self.invalidate()
        if cached is not None and self.token_current(cached[0]): self.prepared=cached
        if not self.view._closing: self.view.plotter.render()

    def restart(self,*_):
        self.timer.stop(); self.playing=False
        if self.timeline is None or not self.current():
            self.stop(); self.toggle(); return
        self.elapsed=0.; self.base=0.; self.anchor=perf_counter()
        self.started=True; self.playing=True; self.timer.start(); self.redraw()

    def invalidate(self,*_):
        self.pending_token=None; self.after_prepare=None; self.prepared=None
        self.cancel_button.hide(); self.prep_progress.hide()
        if self.worker is not None: self.worker.requestInterruption()
        if self.video is not None: self.video.abort(restore=False)
        self.timer.stop(); self.playing=False; self.timeline=None; self.token=None; self.started=False; self.elapsed=0.
        if self.actors is not None: self.actors.close(); self.actors=None
        self.visibility.restore()
        with QSignalBlocker(self.seekbar): self.seekbar.setValue(0)
        self.warning_details=''; self.details.hide(); self.label.setToolTip(''); self.label.setText('Geometric preview — Play to prepare current path')

    def close_preview(self,*_):
        self.activated=False; self.invalidate(); self.transition.stop()
        if self.view._closing or self.window._closing: self.hide(); self.closing_panel=False
        elif not self.isVisible():
            self.expanded=False; self.controls.hide(); self.controls.setMaximumHeight(0); self.arrow.setArrowType(Qt.ArrowType.UpArrow); self.closing_panel=False
        else: self.closing_panel=True; self.set_expanded(False)
        if not self.view._closing: self.view.plotter.render()


def ensure_panel(window):
    if getattr(window,'_closing',False): return None
    factory=getattr(window,'_factory',None)
    view=getattr(factory,'scene',None) if window._factory_active else getattr(window,'_viewer',None)
    if view is None or getattr(view,'_closing',False): return None
    panel=getattr(view,'_v74_panel',None)
    if panel is None:
        panel=Panel(window,view); view._v74_panel=panel
    if panel.isHidden(): panel.show()
    return panel


def animation_space(window):
    focus = QApplication.focusWidget()
    if QApplication.activeModalWidget() is not None or QApplication.activePopupWidget() is not None:
        return
    if isinstance(focus,(QLineEdit,QTextEdit,QPlainTextEdit,QAbstractSpinBox,QComboBox)):
        return
    panel = ensure_panel(window)
    if panel is None or not panel.activated or panel.worker is not None or panel.video is not None:
        return
    try:
        context(window,panel.scope.currentText())
    except Exception:
        return
    panel.toggle()


def install_panel_discovery(window):
    class SpaceFilter(QObject):
        def eventFilter(self, obj, event):
            if event.type() not in (QEvent.Type.ShortcutOverride,QEvent.Type.KeyPress,QEvent.Type.KeyRelease) or event.key() != Qt.Key.Key_Space or event.modifiers() != Qt.KeyboardModifier.NoModifier:
                return False
            if QApplication.activeWindow() is not window or QApplication.activeModalWidget() is not None or QApplication.activePopupWidget() is not None:
                return False
            focus=QApplication.focusWidget()
            if isinstance(focus,(QLineEdit,QTextEdit,QPlainTextEdit,QAbstractSpinBox,QComboBox)):
                return False
            panel=ensure_panel(window)
            if panel is None or not panel.activated:
                return False
            event.accept()
            if event.type()==QEvent.Type.KeyPress and not event.isAutoRepeat() and panel.worker is None and panel.video is None:
                animation_space(window)
            return True
    window._animation_space_filter=SpaceFilter(window)
    QApplication.instance().installEventFilter(window._animation_space_filter)
    timer=QTimer(window); timer.setInterval(250)
    timer.timeout.connect(lambda: ensure_panel(window))
    window._animation_panel_discovery=timer; timer.start()


def open_preview(window):
    panel=ensure_panel(window)
    if panel is None: return
    panel.activated=True; panel.closing_panel=False; panel.show(); panel.set_expanded(True)


def close_preview(window):
    for view in (getattr(window,'_viewer',None),getattr(getattr(window,'_factory',None),'scene',None)):
        panel=getattr(view,'_v74_panel',None)
        if panel is not None: panel.close_preview()
