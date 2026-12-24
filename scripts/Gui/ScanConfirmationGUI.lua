--
-- AutoDrive Enter Target Name GUI
-- V1.1.0.0
--
-- @author Stephan Schlosser
-- @date 08/08/2019

ADScanConfirmationGui = {}
ADScanConfirmationGui.debug = false

local ADScanConfirmationGui_mt = Class(ADScanConfirmationGui, DialogElement)

function ADScanConfirmationGui.new(target)
    local self = DialogElement.new(target, ADScanConfirmationGui_mt)
    self:include(ADGuiDebugMixin)
    return self
end

function ADScanConfirmationGui:onYes()
    self:debugMsg("ADScanConfirmationGui:onYes")
    AutoDrive.scanDialogState = AutoDrive.SCAN_DIALOG_RESULT_YES
    self:onClickBack()
end

function ADScanConfirmationGui:onNo()
    self:debugMsg("ADScanConfirmationGui:onNo")
    AutoDrive.scanDialogState = AutoDrive.SCAN_DIALOG_RESULT_NO
    self:onClickBack()
end

function ADScanConfirmationGui:onClose()
    ADScanConfirmationGui:superClass().onClose(self)
    -- closed without Yes or No (ESC, back, another screen): treat as No, or AutoDrive:update never gets past the dialog
    if AutoDrive.scanDialogState == AutoDrive.SCAN_DIALOG_OPEN then
        self:debugMsg("ADScanConfirmationGui:onClose without answer -> NO")
        AutoDrive.scanDialogState = AutoDrive.SCAN_DIALOG_RESULT_NO
    end
end

