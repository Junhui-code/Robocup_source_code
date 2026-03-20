#ifndef POPUPDIALOG_H
#define POPUPDIALOG_H

#include <ros/ros.h>

#include <QDialog>
#include <QLabel>
#include <QComboBox>
#include <QPushButton>
#include "ComboBoxHeaders.h"

enum Status
{
    ENTERED,
    CANCELLED,
    EMPTY
};

namespace virtual_wp_creation
{
    class popupDialog : public QDialog 
    {
        Q_OBJECT

        public:
         popupDialog(QWidget* parent = nullptr);
         ~popupDialog();

         void populateComboBox(QComboBox* comboBox, const QStringList& list);

         QString selectedWorkStation;
         QString selectedTableHeight;
         QString selectedAlignDistance;

         Status status;

        public slots:
         void on_enter_clicked();
         void on_cancel_clicked();

        private:

         void QDialogUI_init();
            QLabel* labelWorkStation;
            QLabel* labelTableHeight;
            QLabel* labelAlignDistance;

            QComboBox* comboBoxWorkStation;
            QComboBox* comboBoxTableHeight;
            QComboBox* comboBoxAlignDistance;

            QPushButton* buttonEnter;
            QPushButton* buttonCancel;
    };
} // end namespace virtual_wp_creation

#endif // POPUPDIALOG_H