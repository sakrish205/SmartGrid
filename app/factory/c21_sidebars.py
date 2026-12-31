"""Native splitter-based Factory sidebars; UI preferences only."""
from PySide6.QtCore import QSignalBlocker, Qt, QTimer
from PySide6.QtGui import QColor, QPalette
from PySide6.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QScrollArea,
    QSizePolicy,
    QSplitter,
    QStyle,
    QToolButton,
    QVBoxLayout,
    QWidget,
)


def light_panel(widget):
    """Fill native scroll/stack surfaces independently of the OS dark palette."""
    palette=widget.palette()
    for role,colour in ((QPalette.ColorRole.Window,'#f0f0f0'),(QPalette.ColorRole.Base,'#f0f0f0'),
                        (QPalette.ColorRole.WindowText,'#222222'),(QPalette.ColorRole.Text,'#222222')):
        palette.setColor(role,QColor(colour))
    widget.setPalette(palette)
    widget.setAutoFillBackground(True)
    widget.setAttribute(Qt.WidgetAttribute.WA_StyledBackground,True)


class _Pane(QWidget):
    def __init__(self, body, side, callback):
        super().__init__()
        self.setObjectName('FactorySidebarPane')
        self.setStyleSheet('QWidget#FactorySidebarPane, QScrollArea#FactorySidebarScroll, '
                           'QWidget#FactorySidebarViewport {background:#f0f0f0; border:none;}')
        light_panel(self)
        self.body=body; self.side=side
        self.setSizePolicy(QSizePolicy.Policy.Preferred,QSizePolicy.Policy.Expanding)
        layout=QVBoxLayout(self); layout.setContentsMargins(0,0,0,0); layout.setSpacing(0)
        header=QHBoxLayout(); header.setContentsMargins(4,2,4,2); layout.addLayout(header)
        self.title=QLabel('Workpieces' if side=='left' else 'Factory Setup')
        self.button=QToolButton(); self.button.setAutoRaise(True); self.button.clicked.connect(lambda _=False:callback(side))
        header.addWidget(self.title,1); header.addWidget(self.button)
        self.scroll=QScrollArea(self);self.scroll.setObjectName('FactorySidebarScroll');self.scroll.setWidgetResizable(True)
        self.scroll.viewport().setObjectName('FactorySidebarViewport')
        light_panel(self.scroll);light_panel(self.scroll.viewport())
        self.scroll.setFrameShape(QFrame.Shape.NoFrame)
        self.scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.scroll.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        self.scroll.setMinimumHeight(0);self.scroll.setSizePolicy(QSizePolicy.Policy.Ignored,QSizePolicy.Policy.Expanding)
        self.scroll.setWidget(body);light_panel(body);layout.addWidget(self.scroll,1)
    def expanded(self, value):
        self.title.setVisible(value); self.body.setVisible(value); self.scroll.setVisible(value)
        self.setMinimumWidth(250 if value else 40); self.setMaximumWidth(640 if value else 40)
        toward_left=(self.side=='left')==value
        icon=QStyle.StandardPixmap.SP_ArrowLeft if toward_left else QStyle.StandardPixmap.SP_ArrowRight
        self.button.setIcon(self.style().standardIcon(icon))
        label=('Collapse ' if value else 'Expand ')+('Workpieces' if self.side=='left' else 'Factory Setup')
        self.button.setToolTip(label); self.button.setAccessibleName(label)


class SidebarLayout:
    DEFAULT={'left':300,'right':340}
    def __init__(self,controller):
        self.c=controller; self.settings=controller._factory_settings
        self.widths={side:max(250,min(640,self.settings.value(f'c21/{side}_width',width,type=int))) for side,width in self.DEFAULT.items()}
        self.desired={side:self.settings.value(f'c21/{side}_expanded',side=='left',type=bool) for side in self.DEFAULT}
        self.maximized=False; self._effective=None; self._adjusting=False
        controller.container_layout.removeWidget(controller.panel)
        self.splitter=QSplitter(Qt.Orientation.Horizontal,controller.container)
        self.splitter.setObjectName('FactoryWorkspaceSplitter'); self.splitter.setChildrenCollapsible(False); self.splitter.setHandleWidth(5)
        self.splitter.setStyleSheet('QSplitter#FactoryWorkspaceSplitter::handle {background:#b0b0b0;}')
        self.panes={
            'left':_Pane(controller.panel,'left',self.toggle),
            'right':_Pane(controller.setup_panel,'right',self.toggle)}
        self.splitter.addWidget(self.panes['left']); self.splitter.addWidget(controller.scene); self.splitter.addWidget(self.panes['right'])
        for i,factor in enumerate((0,1,0)): self.splitter.setStretchFactor(i,factor)
        controller.container_layout.addWidget(self.splitter,1)
        self.splitter.splitterMoved.connect(self._moved)
        self.apply(force=True)
    def _store(self):
        for side in self.DEFAULT:
            self.settings.setValue(f'c21/{side}_width',self.widths[side]); self.settings.setValue(f'c21/{side}_expanded',self.desired[side])
        self.settings.sync()
    def _remember_sizes(self):
        if self._effective is None or self.maximized or self._adjusting: return
        sizes=self.splitter.sizes()
        if len(sizes)!=3: return
        for side,index in (('left',0),('right',2)):
            if self._effective[side] and sizes[index]>=250:
                self.widths[side]=max(250,min(640,sizes[index]))
    def _moved(self,*_):
        if self._adjusting: return
        self._remember_sizes(); self._store()
    def toggle(self,side):
        self.set_expanded(side,not self.desired[side])
    def set_expanded(self,side,value):
        self._remember_sizes(); self.desired[side]=bool(value); self._store(); self.apply(force=True)
    def set_maximized(self,value):
        value=bool(value)
        if value==self.maximized: return
        self._remember_sizes(); self.maximized=value; self.apply(force=True)
    def reset(self):
        self.widths=dict(self.DEFAULT); self.desired={'left':True,'right':False}; self._store(); self.apply(force=True)
    def apply(self,force=False):
        models=bool(self.c.workspace.ordered_models())
        effective={'left':self.desired['left'],'right':self.desired['right'] and models}
        self.panes['right'].button.setEnabled(models)
        self.c.panel_preference=self.desired['left']
        with QSignalBlocker(self.c.manage_button), QSignalBlocker(self.c.arrange_button):
            self.c.manage_button.setChecked(effective['left']); self.c.arrange_button.setChecked(effective['right'])
        if not force and effective==self._effective: return
        self._effective=effective
        self._adjusting=True
        try:
            for side,pane in self.panes.items():
                pane.expanded(effective[side]); pane.setVisible(not self.maximized)
            self._restore_sizes()
        finally: self._adjusting=False
        QTimer.singleShot(0,self._restore_sizes)
    def _restore_sizes(self):
        if self.maximized or self._effective is None: return
        if not self.splitter.isVisible(): return
        left=self.widths['left'] if self._effective['left'] else 40
        right=self.widths['right'] if self._effective['right'] else 40
        width=max(1,self.splitter.width()-2*self.splitter.handleWidth())
        # QSplitter additionally enforces pane limits and gives the remainder to the viewport.
        old=self._adjusting; self._adjusting=True
        try: self.splitter.setSizes([left,max(200,width-left-right),right])
        finally: self._adjusting=old
