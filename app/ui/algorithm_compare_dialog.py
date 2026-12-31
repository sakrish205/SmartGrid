"""Preview.6C read-only comparison of completed Standard Mode coverage reports."""
from __future__ import annotations

from PySide6.QtCore import Qt
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (
    QApplication,
    QDialog,
    QFileDialog,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
)

from app.path.algorithm_comparison import FIELDS, MODES, assess, csv_text, format_value


def show_comparison_dialog(parent, stored):
    records = [stored[x] for x in MODES if x in stored]
    dlg = QDialog(parent)
    dlg.setWindowTitle('Algorithm Comparison — Preview.6C')
    dlg.resize(890, 670)
    dlg.setStyleSheet(
        'QDialog{background:#f5f6f8;color:#202936;}'
        'QLabel{color:#202936;background:transparent;}'
        'QPushButton{background:#e3eaf2;color:#172536;border:1px solid #a9b7c8;'
        'padding:7px 14px;border-radius:4px;min-height:22px;}'
        'QPushButton:hover{background:#d5e4f5;}'
        'QPushButton:pressed{background:#bfd5f2;}'
    )
    layout = QVBoxLayout(dlg)
    subtitle = QLabel('Session results captured when you opened each Coverage Report. Current path is not changed.')
    subtitle.setWordWrap(True)
    layout.addWidget(subtitle)
    table = QTableWidget(len(FIELDS), 1 + len(MODES), dlg)
    table.setHorizontalHeaderLabels(['Parameter', *MODES])
    table.verticalHeader().hide()
    table.setAlternatingRowColors(True)
    table.setStyleSheet(
        'QTableWidget{background:#ffffff;color:#202936;alternate-background-color:#edf2f8;'
        'gridline-color:#cad3df;selection-background-color:#1765b3;selection-color:#ffffff;}'
        'QHeaderView::section{background:#dce6f1;color:#152435;border:1px solid #aab9ca;'
        'padding:7px;font-weight:600;}'
        'QTableCornerButton::section{background:#dce6f1;border:1px solid #aab9ca;}'
    )
    table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
    for row, (key, label) in enumerate(FIELDS):
        label_item = QTableWidgetItem(label)
        label_item.setForeground(QColor('#202936'))
        table.setItem(row, 0, label_item)
        for col, mode in enumerate(MODES, 1):
            value = stored[mode]['values'].get(key) if mode in stored else None
            item = QTableWidgetItem(format_value(key, value))
            item.setForeground(QColor('#202936'))
            item.setTextAlignment(Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignRight)
            table.setItem(row, col, item)
    table.setColumnWidth(0, 275)
    for col in range(1, 4): table.setColumnWidth(col, 180)
    layout.addWidget(table)
    warnings = QLabel('\n'.join('• ' + msg for msg in assess(records)))
    warnings.setWordWrap(True)
    warnings.setStyleSheet('color:#7d4d09; background:#fff8e9; padding:8px; border-radius:4px;')
    layout.addWidget(warnings)
    buttons = QHBoxLayout()
    def copy_table():
        import csv
        import io
        text = csv_text(records)
        src = csv.reader(io.StringIO(text))
        QApplication.clipboard().setText('\n'.join('\t'.join(row) for row in src))
    def save_csv():
        path, _ = QFileDialog.getSaveFileName(dlg, 'Export Algorithm Comparison',
            'SmartGrid_Algorithm_Comparison.csv', 'CSV files (*.csv)')
        if not path: return
        try:
            with open(path, 'w', encoding='utf-8-sig', newline='') as f:
                f.write(csv_text(records))
        except OSError as exc:
            QMessageBox.warning(dlg, 'Cannot save comparison', str(exc))
    copy_button = QPushButton('Copy Table')
    copy_button.clicked.connect(copy_table)
    export_button = QPushButton('Export CSV...')
    export_button.clicked.connect(save_csv)
    close_button = QPushButton('Close')
    close_button.clicked.connect(dlg.accept)
    for button in (copy_button, export_button, close_button): buttons.addWidget(button)
    layout.addLayout(buttons)
    dlg.exec()
