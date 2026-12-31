"""Non-modal ribbon source-unit control, independent of display/path units."""
from PySide6.QtCore import QSignalBlocker, Signal
from PySide6.QtWidgets import QComboBox, QLabel, QVBoxLayout, QWidget

from .units import SOURCE_UNITS


class SourceUnitControl(QWidget):
    requested=Signal(str)

    def __init__(self,parent=None,*,compact=False):
        super().__init__(parent)
        layout=QVBoxLayout(self);layout.setContentsMargins(0,0,0,0);layout.setSpacing(3)
        self.combo=QComboBox(self)
        self.combo.addItem('Auto Detect','AUTO')
        for unit in SOURCE_UNITS:
            self.combo.addItem({'um':'µm','in':'inch','ft':'ft'}.get(unit,unit),unit)
        self.combo.setMinimumWidth(118 if not compact else 108)
        self.combo.setAccessibleName('Geometry source unit')
        self.status=QLabel('No model selected',self);self.status.setWordWrap(False)
        self.status.setStyleSheet('font-size:10px;')
        self.status.setMinimumWidth(118)
        self.dimensions=QLabel('',self);self.dimensions.setStyleSheet('font-size:10px;')
        self.dimensions.setMinimumWidth(118);self.dimensions.setMaximumWidth(160)
        layout.addWidget(self.combo);layout.addWidget(self.status);layout.addWidget(self.dimensions)
        if compact:
            self.status.hide();self.dimensions.hide()
            self.combo.setMaximumWidth(155)
        # activated is also emitted when a user explicitly reselects an
        # unchanged unit; programmatic presentation is never an edit.
        self.combo.activated.connect(self._request_index)
        self.present(None,None,False)

    def _request_index(self,index):
        unit=self.combo.itemData(index)
        if self.combo.isEnabled() and unit is not None:self.requested.emit(unit)

    def present(self,resolution,geometry,enabled=True,source_unit=None,*,pending=None,unavailable_reason=None):
        unit=resolution.unit if resolution is not None else source_unit
        request=resolution.requested if resolution is not None else ('AUTO' if unit=='STEP' or unit is None else unit)
        name={'um':'µm','in':'inch','STEP':'CAD → mm'}.get(unit,unit)
        auto_text='Auto Detect'
        if unit=='STEP':auto_text='Auto · CAD'
        elif unit is not None and resolution is not None:
            auto_text='Auto · '+name
        with QSignalBlocker(self.combo):
            self.combo.setItemText(0,auto_text)
            self.combo.setCurrentIndex(max(0,self.combo.findData(pending or request)))
        self.combo.setEnabled(bool(enabled and pending is None and unit not in (None,'STEP')))
        if unit is None:
            self.status.setText(unavailable_reason or 'No model selected');self.dimensions.clear()
            tip=unavailable_reason or 'Geometry is detected automatically on import.'
            self.setToolTip(tip);self.combo.setToolTip(tip);self.status.setToolTip(tip);self.dimensions.setToolTip(tip);return
        status=resolution.status if resolution is not None else 'Manual'
        self.status.setText('CAD → mm' if unit=='STEP' else name+' · '+status)
        evidence=resolution.detection if resolution is not None else None
        factor=(evidence.scale_to_mm if evidence is not None else None) if unit=='STEP' else SOURCE_UNITS[unit]
        dimensions='';self.dimensions.clear()
        if geometry is not None:
            dims=getattr(geometry,'bbox_extents',None)
            if dims is None and hasattr(geometry,'bbox_min'):dims=geometry.bbox_max-geometry.bbox_min
            if dims is not None:
                dimensions='\nX × Y × Z: '+' × '.join(f'{v:.7g}' for v in dims)+' mm'
                self.dimensions.setText('×'.join(f'{v:.4g}' for v in dims)+' mm')
        message=f'Source: {name} · {status}'+(f'\nScaling to mm: {factor:g}×' if factor is not None else '\nEmbedded CAD scaling')+dimensions
        if evidence is not None:message+='\n'+evidence.evidence
        if unavailable_reason:message+='\n'+unavailable_reason
        if pending is not None:
            self.status.setText('Updating geometry…');message+='\nUpdating geometry; previous dimensions remain until commit.'
        self.setToolTip(message);self.combo.setToolTip(message);self.status.setToolTip(message);self.dimensions.setToolTip(message)

    def present_selection(self, models, enabled=True, *, pending=None, unavailable_reason=None):
        models = tuple(models)
        if len(models) <= 1:
            model = models[0] if models else None
            self.present(getattr(model,'unit_resolution',None), getattr(model,'geometry',None),
                         enabled, getattr(model,'source_unit',None), pending=pending,
                         unavailable_reason=unavailable_reason)
            return
        units = {m.source_unit for m in models}
        requests = {getattr(m.unit_resolution,'requested',m.source_unit) for m in models}
        with QSignalBlocker(self.combo):
            self.combo.setItemText(0,'Auto Detect')
            self.combo.setCurrentIndex(self.combo.findData(pending or next(iter(requests))) if pending or len(requests)==1 else -1)
            self.combo.setPlaceholderText('Mixed units')
        compatible = bool(units.intersection(SOURCE_UNITS))
        self.combo.setEnabled(bool(enabled and compatible and pending is None))
        self.status.setText('Updating geometry…' if pending else f'{len(models)} selected · '+(next(iter(units)) if len(units)==1 and None not in units else 'Mixed units'))
        self.dimensions.clear()
        tip = 'Unit override applies to selected mesh workpieces; embedded CAD scale is preserved.'
        if unavailable_reason: tip += '\n'+unavailable_reason
        self.setToolTip(tip); self.combo.setToolTip(tip); self.status.setToolTip(tip); self.dimensions.setToolTip(tip)
