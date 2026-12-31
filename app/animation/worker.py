from PySide6.QtCore import QThread, Signal

from .preparation import prepare


class PreparationWorker(QThread):
    progress=Signal(str)
    outcome=Signal(object)
    def __init__(self,request,parent):
        super().__init__(parent); self.request=request
    def run(self):
        try:
            result=prepare(self.request,self.isInterruptionRequested,self.progress.emit)
            self.outcome.emit((result,None))
        except InterruptedError: self.outcome.emit((None,None))
        except Exception as exc: self.outcome.emit((None,f'{type(exc).__name__}: {exc}'))
