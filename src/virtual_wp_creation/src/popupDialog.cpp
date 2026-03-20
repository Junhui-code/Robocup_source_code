#include "popupDialog.h"

#include <QVBoxLayout>
#include <QHBoxLayout>

namespace virtual_wp_creation
{
    popupDialog::popupDialog(QWidget* parent) : QDialog(parent) 
    {
        QDialogUI_init();
        connect(buttonEnter, &QPushButton::clicked, this, &popupDialog::on_enter_clicked);
        connect(buttonCancel, &QPushButton::clicked, this, &popupDialog::on_cancel_clicked);
    }
    
    popupDialog::~popupDialog()
    {
        // Delete any other dynamically allocated resources
        delete labelWorkStation;
        delete comboBoxWorkStation;
        delete labelTableHeight;
        delete comboBoxTableHeight;
        delete labelAlignDistance;
        delete comboBoxAlignDistance;
        delete buttonEnter;
        delete buttonCancel;  
    }

  void popupDialog::on_enter_clicked()
  {
    selectedWorkStation     = comboBoxWorkStation->currentText();
    selectedTableHeight     = comboBoxTableHeight->currentText();
    selectedAlignDistance   = comboBoxAlignDistance->currentText();

    if (selectedAlignDistance == "no aligmn")
      selectedAlignDistance = "-1.0";

    else if (selectedAlignDistance == "10cm")
      selectedAlignDistance = "0.045";
          
    else if (selectedAlignDistance == "15cm")
      selectedAlignDistance = "0.065";
          
    else if (selectedAlignDistance == "20cm(recommended)")
      selectedAlignDistance = "0.115";

    else
    {
      ROS_ERROR("aligment selection error.");
      return;
    }

    if (selectedTableHeight == "0cm")
      selectedTableHeight = "0.0";

    else if (selectedTableHeight == "5cm")
      selectedTableHeight = "0.05";
          
    else if (selectedTableHeight == "10cm")
      selectedTableHeight = "0.10";
          
    else if (selectedTableHeight == "15cm")
      selectedTableHeight = "0.15";

    else
    {
      ROS_ERROR("Table Height selection error.");
      return;
    }

    ROS_INFO("Selected Work Station: %s", selectedWorkStation.toStdString().c_str());
    ROS_INFO("Selected Table Height: %s", selectedTableHeight.toStdString().c_str());
    ROS_INFO("Selected Align Distance: %s", selectedAlignDistance.toStdString().c_str());

    status = ENTERED;
    accept();
  }

  void popupDialog::on_cancel_clicked()
  {
    status = CANCELLED;
    reject();
  }

  void popupDialog::QDialogUI_init()
  {
    labelWorkStation    = new QLabel("Select Work Station:");
    labelTableHeight    = new QLabel("Select Table Height:");
    labelAlignDistance  = new QLabel("Select Align Distance:");

    comboBoxWorkStation   = new QComboBox;
    comboBoxTableHeight   = new QComboBox;
    comboBoxAlignDistance = new QComboBox;

    buttonEnter   = new QPushButton("Enter");
    buttonCancel  = new QPushButton("Stop");

    QVBoxLayout* mainLayout = new QVBoxLayout;
    QHBoxLayout* layoutWorkStation = new QHBoxLayout;
    QHBoxLayout* layoutTableHeight = new QHBoxLayout;
    QHBoxLayout* layoutAlignDistance = new QHBoxLayout;
    QHBoxLayout* buttonLayout = new QHBoxLayout;

    layoutWorkStation->addWidget(labelWorkStation);
    layoutWorkStation->addWidget(comboBoxWorkStation);

    layoutTableHeight->addWidget(labelTableHeight);
    layoutTableHeight->addWidget(comboBoxTableHeight);

    layoutAlignDistance->addWidget(labelAlignDistance);
    layoutAlignDistance->addWidget(comboBoxAlignDistance);
  
    buttonLayout->addWidget(buttonEnter);
    buttonLayout->addWidget(buttonCancel);

    mainLayout->addLayout(layoutWorkStation);
    mainLayout->addLayout(layoutTableHeight);
    mainLayout->addLayout(layoutAlignDistance);
    mainLayout->addLayout(buttonLayout);

    setLayout(mainLayout);

    //Populate QComboBoxes with it respective data
    populateComboBox(comboBoxWorkStation, ComboBoxHeaders::ws);
    populateComboBox(comboBoxTableHeight, ComboBoxHeaders::tableHeight);
    populateComboBox(comboBoxAlignDistance, ComboBoxHeaders::alignDistance);
  }

  void popupDialog::populateComboBox(QComboBox* comboBox, const QStringList& list)
  {
    if (!comboBox)
    {
        ROS_ERROR ("QComboBox is nullptr.");
        return;
    }

    comboBox->clear();  // Clear existing items in the combo box

    for (const auto& object : list)
    {
      comboBox->addItem(object);
    }
  }
} // end namespace virtual_wp_creation