"""Deterministic GUI-thread frame capture with bounded FFmpeg input."""
import math
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

import numpy as np


def frame_times(duration,fps,speed):
    if not all(math.isfinite(x) for x in (duration,fps,speed)) or duration<0 or fps<=0 or speed<=0: raise ValueError('Invalid video timing')
    for i in range(math.ceil(duration*fps/speed)+1): yield min(duration,i*speed/fps)


def compatible_video_filter(source_size, output_size):
    """Explicit even dimensions, compatible with older FFmpeg scale filters."""
    w,h=map(int,source_size); ow,oh=map(int,output_size)
    if min(w,h,ow,oh)<2 or ow%2 or oh%2:
        raise ValueError('Invalid source or output dimensions')
    scale=min(ow/w,oh/h)
    rw=max(2,min(ow,int(w*scale)//2*2))
    rh=max(2,min(oh,int(h*scale)//2*2))
    return f'scale={rw}:{rh}:flags=bicubic,pad={ow}:{oh}:(ow-iw)/2:(oh-ih)/2,setsar=1'


def encoder_path():
    path=shutil.which('ffmpeg')
    if path: return path
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except (ImportError,RuntimeError): raise ValueError('Install an H.264 capable FFmpeg executable and add it to PATH, or enable an existing imageio-ffmpeg installation.')


def start_export(panel):
    from PySide6.QtWidgets import (
        QComboBox,
        QDialog,
        QDialogButtonBox,
        QFileDialog,
        QFormLayout,
        QMessageBox,
    )
    if panel.video is not None or panel.worker is not None: return
    try:
        dialog=QDialog(panel); dialog.setWindowTitle('Export Animation Video'); form=QFormLayout(dialog)
        resolution=QComboBox(); resolution.addItems(['720p','1080p','4K']); resolution.setCurrentText('1080p'); form.addRow('Resolution',resolution)
        fps=QComboBox(); fps.addItems(['24','30','60']); fps.setCurrentText('30'); form.addRow('Frame rate',fps)
        speed=QComboBox(); speed.addItems(['0.25','0.5','1','2','4']); speed.setCurrentText('1'); form.addRow('Speed',speed); form.addRow('Camera',__import__('PySide6.QtWidgets',fromlist=['QLabel']).QLabel('Current View'))
        buttons=QDialogButtonBox(QDialogButtonBox.StandardButton.Ok|QDialogButtonBox.StandardButton.Cancel); buttons.accepted.connect(dialog.accept); buttons.rejected.connect(dialog.reject); form.addRow(buttons)
        if not dialog.exec(): return
        path,_=QFileDialog.getSaveFileName(panel,'Export Animation Video','SmartGrid_Painting.mp4','MP4 video (*.mp4)')
        if not path: return
        path=Path(path); path=path if path.suffix.lower()=='.mp4' else path.with_suffix('.mp4')
        if path.exists() and QMessageBox.question(panel,'Replace file?',str(path))!=QMessageBox.StandardButton.Yes: return
        dims={'720p':(1280,720),'1080p':(1920,1080),'4K':(3840,2160)}[resolution.currentText()]
        from vtkmodules.vtkRenderingCore import vtkCamera
        camera=vtkCamera(); camera.DeepCopy(panel.view.plotter.camera)
        settings=(path,dims,int(fps.currentText()),float(speed.currentText()),camera,tuple(panel.view.plotter.window_size))
        def ready():
            try:
                if not panel.current(): raise ValueError('Route changed')
                if panel.timeline.warning and QMessageBox.question(panel,'Incomplete trajectory','Export only the playable portion? '+panel.timeline.warning)!=QMessageBox.StandardButton.Yes: return
                probe=EncoderProbe(panel,settings); panel.video=probe; probe.start()
            except Exception as exc: QMessageBox.warning(panel,'Video export',str(exc))
        if panel.timeline is None: panel.prepare(ready)
        else: ready()
    except Exception as exc:
        if panel.video is not None: panel.video.abort()
        QMessageBox.warning(panel,'Video export',str(exc))


class EncoderProbe:
    def __init__(self,panel,settings):
        from PySide6.QtCore import QProcess, QTimer
        from PySide6.QtWidgets import QProgressDialog
        self.panel=panel; self.settings=settings; self.exe=encoder_path(); self.closed=False
        self.proc=QProcess(panel); self.proc.finished.connect(self.finished); self.proc.errorOccurred.connect(lambda *_:self.fail('Encoder unavailable'))
        self.timer=QTimer(panel); self.timer.setSingleShot(True); self.timer.timeout.connect(lambda:self.fail('Encoder probe timed out'))
        self.progress=QProgressDialog('Checking video encoder…','Cancel',0,0,panel); self.progress.canceled.connect(self.abort)
    def start(self):
        self.progress.show(); self.timer.start(15000); self.proc.start(self.exe,['-hide_banner','-encoders'])
    def finished(self,code,status):
        if self.closed: return
        if code or b'libx264 ' not in bytes(self.proc.readAllStandardOutput()): self.fail('FFmpeg does not advertise libx264'); return
        self.abort()
        try:
            if not self.panel.current(): raise ValueError('Route changed')
            path,dims,fps,speed,camera,size=self.settings
            session=VideoSession(self.panel,self.exe,path,dims,fps,speed)
            session.camera=camera; session.size=tuple(session.plot.window_size); self.panel.video=session
            try: session.start()
            except Exception: session.abort(); raise
        except Exception as exc: self.fail(str(exc))
    def fail(self,message):
        self.abort()
        from PySide6.QtWidgets import QMessageBox
        QMessageBox.warning(self.panel,'Video export',message)
    def abort(self,*_,restore=True):
        if self.closed: return
        self.closed=True; self.timer.stop(); self.proc.blockSignals(True)
        if self.proc.state()!=self.proc.ProcessState.NotRunning: self.proc.kill()
        self.progress.close(); self.progress.deleteLater(); self.timer.deleteLater()
        if self.proc.state()==self.proc.ProcessState.NotRunning: self.proc.deleteLater()
        else: self.proc.finished.connect(self.proc.deleteLater); self.proc.blockSignals(False)
        if self.panel.video is self: self.panel.video=None


class VideoSession:
    def __init__(self,panel,exe,path,dims,fps,speed):
        from PySide6.QtCore import QProcess, Qt, QTimer
        from PySide6.QtWidgets import QProgressDialog
        from vtkmodules.vtkRenderingCore import vtkCamera
        self.panel=panel; self.path=path; self.dims=dims; self.fps=fps; self.speed=speed; self.exe=exe; self.closed=False; self.index=0; self.finishing=False
        self.total=math.ceil(panel.timeline.total*fps/speed)+1; self.times=iter(frame_times(panel.timeline.total,fps,speed)); self.plot=panel.view.plotter
        self.camera=vtkCamera(); self.camera.DeepCopy(self.plot.camera); self.size=tuple(self.plot.window_size)
        self.saved=(panel.elapsed,panel.started,panel.playing); self.flags=(panel.spray.isChecked(),panel.path.isChecked(),panel.arrows.isChecked())
        fd,tmp=tempfile.mkstemp(suffix='.partial.mp4',dir=path.parent); os.close(fd); self.tmp=Path(tmp)
        self.proc=QProcess(panel); self.proc.setProcessChannelMode(QProcess.ProcessChannelMode.MergedChannels); self.proc.finished.connect(self.finished); self.proc.errorOccurred.connect(self.error)
        self.timer=QTimer(panel); self.timer.setInterval(5); self.timer.timeout.connect(self.step)
        self.progress=QProgressDialog('Rendering video…','Cancel',0,self.total+1,panel); self.progress.setWindowModality(Qt.WindowModality.ApplicationModal); self.progress.setAutoClose(False); self.progress.canceled.connect(self.abort)
        self.warning_actor=None; self.rendering_frame=False
    def start(self):
        p=self.panel; p.timer.stop(); p.playing=False; p.started=True; p.visibility.sync(self.flags[2]); self.progress.show()
        lines=['GEOMETRIC PREVIEW ONLY']
        if p.timeline.warning: lines.append('Incomplete trajectory — see SmartGrid report')
        if p.timeline.notice: lines.append('Connector warnings — see SmartGrid report')
        if p.note.strip(' |'): lines.append('Surface preview limitations — see SmartGrid report')
        self.warning_actor=self.plot.add_text('\n'.join(lines),position='upper_left',font_size=10,name='v74a:video-warning',render=False)
        self.plot.camera.DeepCopy(self.camera)
        self.plot.render()
        image=self.capture()
        self.source_size=(image.shape[1],image.shape[0])
        w,h=self.source_size
        ow,oh=self.dims
        video_filter=compatible_video_filter((w,h),(ow,oh))
        self.proc.start(self.exe,['-y','-hide_banner','-loglevel','error','-nostdin','-f','rawvideo','-pixel_format','rgb24','-video_size',f'{w}x{h}','-framerate',str(self.fps),'-i','pipe:0','-vf',video_filter,'-an','-c:v','libx264','-pix_fmt','yuv420p','-preset','medium','-crf','18','-movflags','+faststart','-f','mp4',str(self.tmp)])
        self.timer.start()
    def capture(self):
        image=np.asarray(self.plot.screenshot(return_img=True,transparent_background=False))
        if image.ndim!=3 or image.shape[2]<3 or image.dtype!=np.uint8: raise ValueError('Invalid viewport RGB frame')
        return np.ascontiguousarray(image[:,:,:3])
    def step(self):
        from PySide6.QtCore import QProcess
        if self.rendering_frame: return
        self.rendering_frame=True
        try:
            if self.closed or self.finishing or self.proc.state()!=QProcess.ProcessState.Running or self.proc.bytesToWrite()>0: return
            if not self.panel.current(): raise ValueError('Route changed during export')
            if self.index>=self.total:
                self.finishing=True; self.proc.closeWriteChannel(); self.progress.setLabelText('Finalizing MP4…'); return
            p=self.panel; t=next(self.times); p.elapsed=t; p.redraw(validated=True)
            image=self.capture()
            if (image.shape[1],image.shape[0])!=self.source_size: raise ValueError('Viewport size changed during export; please retry')
            data=image.tobytes(); written=self.proc.write(data)
            if written!=len(data): raise OSError('Encoder did not accept full frame')
            self.index+=1; self.progress.setValue(self.index)
        except Exception as exc: self.fail(str(exc))
        finally: self.rendering_frame=False
    def error(self,*_):
        if not self.closed: self.fail('FFmpeg process failed: '+self.proc.errorString())
    def finished(self,code,status):
        if self.closed: return
        if code or not self.finishing or self.index!=self.total or not self.tmp.is_file() or self.tmp.stat().st_size==0:
            self.fail('FFmpeg encoding failed: '+bytes(self.proc.readAll()).decode(errors='replace')[-2000:]); return
        try: os.replace(self.tmp,self.path)
        except OSError as exc: self.fail(str(exc)); return
        self.progress.setValue(self.total+1); self.cleanup(True)
        from PySide6.QtWidgets import QMessageBox
        QMessageBox.information(self.panel,'Video exported',str(self.path))
    def fail(self,message):
        self.abort()
        from PySide6.QtWidgets import QMessageBox
        QMessageBox.warning(self.panel,'Video export',message)
    def abort(self,*_,restore=True): self.cleanup(restore)
    def cleanup(self,restore):
        if self.closed: return
        self.closed=True; self.timer.stop(); self.proc.blockSignals(True)
        if self.proc.state()!=self.proc.ProcessState.NotRunning: self.proc.kill(); self.proc.waitForFinished(3000)
        self.tmp.unlink(missing_ok=True); self.progress.close(); self.progress.deleteLater(); self.timer.deleteLater(); self.proc.deleteLater()
        p=self.panel; p.video=None
        if self.warning_actor is not None: self.plot.remove_actor(self.warning_actor,render=False)
        if restore: self.plot.camera.DeepCopy(self.camera)
        if restore and p.timeline is not None and p.current():
            from time import perf_counter
            p.elapsed,p.started,p.playing=self.saved
            if not p.started: p.visibility.restore()
            p.redraw(validated=True)
            if not p.started: p.visibility.restore(); self.plot.render()
            if p.playing: p.base=p.elapsed; p.anchor=perf_counter(); p.timer.start()
