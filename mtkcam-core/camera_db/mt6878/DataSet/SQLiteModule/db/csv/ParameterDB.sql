BEGIN TRANSACTION;
CREATE TABLE "ae_ParamMap" (
	"ae_ParamMapID"	INTEGER NOT NULL UNIQUE,
	"db_SensorIDAE"	INTEGER DEFAULT 0,
	"db_AppIDAE"	INTEGER DEFAULT 0,
	"db_ActionIDAE"	INTEGER DEFAULT 0,
	"db_FlashIDAE"	INTEGER DEFAULT 0,
	"db_ProjectIDAE"	INTEGER DEFAULT 0,
	"db_FeatureIDAE"	INTEGER DEFAULT 0,
	"db_SensorFeatureIDAE"	INTEGER DEFAULT 0,
	"db_CustomFeatureIDAE"	INTEGER DEFAULT 0,
	"db_CustomIDAE"	INTEGER DEFAULT 0,
	"db_SensorModeIDAE"	INTEGER DEFAULT 0,
	"db_FPSIDAE"	INTEGER DEFAULT 0,
	"db_CameraModuleIDAE"	INTEGER DEFAULT 0,
	"ae_group_ParamID"	INTEGER DEFAULT 0,
	"ae_grouppline_ParamID"	INTEGER DEFAULT 0,
	PRIMARY KEY("ae_ParamMapID")
);
CREATE TABLE "af_ParamMap" (
	"af_ParamMapID"	INTEGER NOT NULL UNIQUE,
	"db_CustomIDAF"	INTEGER DEFAULT 0,
	"db_ProjectIDAF"	INTEGER DEFAULT 0,
	"db_SensorIDAF"	INTEGER DEFAULT 0,
	"db_ActionIDAF"	INTEGER DEFAULT 0,
	"db_SensorModeIDAF"	INTEGER DEFAULT 0,
	"db_AppIDAF"	INTEGER DEFAULT 0,
	"db_CameraModuleIDAF"	INTEGER DEFAULT 0,
	"af_ParamID"	INTEGER DEFAULT 0,
	PRIMARY KEY("af_ParamMapID")
);
CREATE TABLE "awb_ParamMap" (
	"awb_ParamMapID"	INTEGER NOT NULL UNIQUE,
	"db_CustomIDAWB"	INTEGER DEFAULT 0,
	"db_ProjectIDAWB"	INTEGER DEFAULT 0,
	"db_SensorIDAWB"	INTEGER DEFAULT 0,
	"db_ActionIDAWB"	INTEGER DEFAULT 0,
	"db_SensorModeIDAWB"	INTEGER DEFAULT 0,
	"db_AppIDAWB"	INTEGER DEFAULT 0,
	"db_CameraModuleIDAWB"	INTEGER DEFAULT 0,
	"db_SensorFeatureIDAWB"	INTEGER DEFAULT 0,
	"db_CustomFeatureIDAWB"	INTEGER DEFAULT 0,
    "db_FeatureIDAWB"	INTEGER DEFAULT 0,
	"awb_ParamID"	INTEGER DEFAULT 0,
	PRIMARY KEY("awb_ParamMapID")
);
CREATE TABLE "awbsync_ParamMap" (
	"awbsync_ParamMapID"	INTEGER NOT NULL UNIQUE,
	"db_CustomIDAWBSync"	INTEGER DEFAULT 0,
	"db_ProjectIDAWBSync"	INTEGER DEFAULT 0,
	"db_SensorIDAWBSync"	INTEGER DEFAULT 0,
	"db_ActionIDAWBSync"	INTEGER DEFAULT 0,
	"db_SensorModeIDAWBSync"	INTEGER DEFAULT 0,
	"db_AppIDAWBSync"	INTEGER DEFAULT 0,
	"db_CameraModuleIDAWBSync"	INTEGER DEFAULT 0,
	"awbsync_ParamID"	INTEGER DEFAULT 0,
	PRIMARY KEY("awbsync_ParamMapID")
);
CREATE TABLE "db_Action" (
	"db_ActionID"	INTEGER NOT NULL UNIQUE,
	"db_ActionOrder"	INTEGER DEFAULT 0,
	"db_ActionName"	TEXT UNIQUE,
	"db_ActionIDAF"	INTEGER DEFAULT 0,
	"db_ActionIDFlash"	INTEGER DEFAULT 0,
	"db_ActionIDTone"	INTEGER DEFAULT 0,
	"db_ActionIDPD"	INTEGER DEFAULT 0,
	"db_ActionIDAE"	INTEGER DEFAULT 0,
	"db_ActionIDAWB"	INTEGER DEFAULT 0,
	"db_ActionIDFeature"	INTEGER DEFAULT 0,
	"db_ActionIDAWBSync"	INTEGER DEFAULT 0,
	"db_ActionIDFlashCali"	INTEGER DEFAULT 0,
	"db_ActionIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_ActionID")
);
CREATE TABLE "db_App" (
	"db_AppID"	INTEGER NOT NULL UNIQUE,
	"db_AppOrder"	INTEGER DEFAULT 0,
	"db_AppName"	TEXT UNIQUE,
	"db_AppIDAF"	INTEGER DEFAULT 0,
	"db_AppIDFlash"	INTEGER DEFAULT 0,
	"db_AppIDTone"	INTEGER DEFAULT 0,
	"db_AppIDPD"	INTEGER DEFAULT 0,
	"db_AppIDAE"	INTEGER DEFAULT 0,
	"db_AppIDAWB"	INTEGER DEFAULT 0,
	"db_AppIDFeature"	INTEGER DEFAULT 0,
	"db_AppIDAWBSync"	INTEGER DEFAULT 0,
	"db_AppIDFlashCali"	INTEGER DEFAULT 0,
	"db_AppIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_AppID")
);
CREATE TABLE "db_AppSize" (
	"db_AppSizeID"	INTEGER NOT NULL UNIQUE,
	"db_AppSizeOrder"	INTEGER DEFAULT 0,
	"db_AppSizeName"	TEXT UNIQUE,
	"db_AppSizeIDAF"	INTEGER DEFAULT 0,
	"db_AppSizeIDFlash"	INTEGER DEFAULT 0,
	"db_AppSizeIDTone"	INTEGER DEFAULT 0,
	"db_AppSizeIDPD"	INTEGER DEFAULT 0,
	"db_AppSizeIDAE"	INTEGER DEFAULT 0,
	"db_AppSizeIDAWB"	INTEGER DEFAULT 0,
	"db_AppSizeIDFeature"	INTEGER DEFAULT 0,
	"db_AppSizeIDAWBSync"	INTEGER DEFAULT 0,
	"db_AppSizeIDFlashCali"	INTEGER DEFAULT 0,
	"db_AppSizeIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_AppSizeID")
);
CREATE TABLE "db_CameraModule" (
	"db_CameraModuleID"	INTEGER NOT NULL UNIQUE,
	"db_CameraModuleOrder"	INTEGER DEFAULT 0,
	"db_CameraModuleName"	TEXT UNIQUE,
	"db_CameraModuleIDAF"	INTEGER DEFAULT 0,
	"db_CameraModuleIDFlash"	INTEGER DEFAULT 0,
	"db_CameraModuleIDTone"	INTEGER DEFAULT 0,
	"db_CameraModuleIDPD"	INTEGER DEFAULT 0,
	"db_CameraModuleIDAE"	INTEGER DEFAULT 0,
	"db_CameraModuleIDAWB"	INTEGER DEFAULT 0,
	"db_CameraModuleIDFeature"	INTEGER DEFAULT 0,
	"db_CameraModuleIDAWBSync"	INTEGER DEFAULT 0,
	"db_CameraModuleIDFlashCali"	INTEGER DEFAULT 0,
	"db_CameraModuleIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_CameraModuleID")
);
CREATE TABLE "db_Custom" (
	"db_CustomID"	INTEGER NOT NULL UNIQUE,
	"db_CustomOrder"	INTEGER DEFAULT 0,
	"db_CustomName"	TEXT UNIQUE,
	"db_CustomIDAF"	INTEGER DEFAULT 0,
	"db_CustomIDFlash"	INTEGER DEFAULT 0,
	"db_CustomIDTone"	INTEGER DEFAULT 0,
	"db_CustomIDPD"	INTEGER DEFAULT 0,
	"db_CustomIDAE"	INTEGER DEFAULT 0,
	"db_CustomIDAWB"	INTEGER DEFAULT 0,
	"db_CustomIDFeature"	INTEGER DEFAULT 0,
	"db_CustomIDAWBSync"	INTEGER DEFAULT 0,
	"db_CustomIDFlashCali"	INTEGER DEFAULT 0,
	"db_CustomIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_CustomID")
);
CREATE TABLE "db_CustomFeature" (
	"db_CustomFeatureID"	INTEGER NOT NULL UNIQUE,
	"db_CustomFeatureOrder"	INTEGER DEFAULT 0,
	"db_CustomFeatureName"	TEXT UNIQUE,
	"db_CustomFeatureIDAF"	INTEGER DEFAULT 0,
	"db_CustomFeatureIDFlash"	INTEGER DEFAULT 0,
	"db_CustomFeatureIDTone"	INTEGER DEFAULT 0,
	"db_CustomFeatureIDPD"	INTEGER DEFAULT 0,
	"db_CustomFeatureIDAE"	INTEGER DEFAULT 0,
	"db_CustomFeatureIDAWB"	INTEGER DEFAULT 0,
	"db_CustomFeatureIDFeature"	INTEGER DEFAULT 0,
	"db_CustomFeatureIDAWBSync"	INTEGER DEFAULT 0,
	"db_CustomFeatureIDFlashCali"	INTEGER DEFAULT 0,
	"db_CustomFeatureIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_CustomFeatureID")
);
CREATE TABLE "db_CustomFeature2" (
	"db_CustomFeature2ID"	INTEGER NOT NULL UNIQUE,
	"db_CustomFeature2Order"	INTEGER DEFAULT 0,
	"db_CustomFeature2Name"	TEXT UNIQUE,
	"db_CustomFeature2IDAF"	INTEGER DEFAULT 0,
	"db_CustomFeature2IDFlash"	INTEGER DEFAULT 0,
	"db_CustomFeature2IDTone"	INTEGER DEFAULT 0,
	"db_CustomFeature2IDPD"	INTEGER DEFAULT 0,
	"db_CustomFeature2IDAE"	INTEGER DEFAULT 0,
	"db_CustomFeature2IDAWB"	INTEGER DEFAULT 0,
	"db_CustomFeature2IDFeature"	INTEGER DEFAULT 0,
	"db_CustomFeature2IDAWBSync"	INTEGER DEFAULT 0,
	"db_CustomFeature2IDFlashCali"	INTEGER DEFAULT 0,
	"db_CustomFeature2IDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_CustomFeature2ID")
);
CREATE TABLE "db_Merge2" (
	"db_Merge2ID"	INTEGER NOT NULL UNIQUE,
	"db_Merge2Order"	INTEGER DEFAULT 0,
	"db_Merge2Name"	TEXT UNIQUE,
	"db_Merge2IDAF"	INTEGER DEFAULT 0,
	"db_Merge2IDFlash"	INTEGER DEFAULT 0,
	"db_Merge2IDTone"	INTEGER DEFAULT 0,
	"db_Merge2IDPD"	INTEGER DEFAULT 0,
	"db_Merge2IDAE"	INTEGER DEFAULT 0,
	"db_Merge2IDAWB"	INTEGER DEFAULT 0,
	"db_Merge2IDFeature"	INTEGER DEFAULT 0,
	"db_Merge2IDAWBSync"	INTEGER DEFAULT 0,
	"db_Merge2IDFlashCali"	INTEGER DEFAULT 0,
	"db_Merge2IDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_Merge2ID")
);
CREATE TABLE "db_Merge" (
	"db_MergeID"	INTEGER NOT NULL UNIQUE,
	"db_MergeOrder"	INTEGER DEFAULT 0,
	"db_MergeName"	TEXT UNIQUE,
	"db_MergeIDAF"	INTEGER DEFAULT 0,
	"db_MergeIDFlash"	INTEGER DEFAULT 0,
	"db_MergeIDTone"	INTEGER DEFAULT 0,
	"db_MergeIDPD"	INTEGER DEFAULT 0,
	"db_MergeIDAE"	INTEGER DEFAULT 0,
	"db_MergeIDAWB"	INTEGER DEFAULT 0,
	"db_MergeIDFeature"	INTEGER DEFAULT 0,
	"db_MergeIDAWBSync"	INTEGER DEFAULT 0,
	"db_MergeIDFlashCali"	INTEGER DEFAULT 0,
	"db_MergeIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_MergeID")
);
CREATE TABLE "db_FPS" (
	"db_FPSID"	INTEGER NOT NULL UNIQUE,
	"db_FPSOrder"	INTEGER DEFAULT 0,
	"db_FPSName"	TEXT UNIQUE,
	"db_FPSIDAF"	INTEGER DEFAULT 0,
	"db_FPSIDFlash"	INTEGER DEFAULT 0,
	"db_FPSIDTone"	INTEGER DEFAULT 0,
	"db_FPSIDPD"	INTEGER DEFAULT 0,
	"db_FPSIDAE"	INTEGER DEFAULT 0,
	"db_FPSIDAWB"	INTEGER DEFAULT 0,
	"db_FPSIDFeature"	INTEGER DEFAULT 0,
	"db_FPSIDAWBSync"	INTEGER DEFAULT 0,
	"db_FPSIDFlashCali"	INTEGER DEFAULT 0,
	"db_FPSIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_FPSID")
);
CREATE TABLE "db_Feature" (
	"db_FeatureID"	INTEGER NOT NULL UNIQUE,
	"db_FeatureOrder"	INTEGER DEFAULT 0,
	"db_FeatureName"	TEXT UNIQUE,
	"db_FeatureIDAF"	INTEGER DEFAULT 0,
	"db_FeatureIDFlash"	INTEGER DEFAULT 0,
	"db_FeatureIDTone"	INTEGER DEFAULT 0,
	"db_FeatureIDPD"	INTEGER DEFAULT 0,
	"db_FeatureIDAE"	INTEGER DEFAULT 0,
	"db_FeatureIDAWB"	INTEGER DEFAULT 0,
	"db_FeatureIDFeature"	INTEGER DEFAULT 0,
	"db_FeatureIDAWBSync"	INTEGER DEFAULT 0,
	"db_FeatureIDFlashCali"	INTEGER DEFAULT 0,
	"db_FeatureIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_FeatureID")
);
CREATE TABLE "db_Flash" (
	"db_FlashID"	INTEGER NOT NULL UNIQUE,
	"db_FlashOrder"	INTEGER DEFAULT 0,
	"db_FlashName"	TEXT UNIQUE,
	"db_FlashIDAF"	INTEGER DEFAULT 0,
	"db_FlashIDFlash"	INTEGER DEFAULT 0,
	"db_FlashIDTone"	INTEGER DEFAULT 0,
	"db_FlashIDPD"	INTEGER DEFAULT 0,
	"db_FlashIDAE"	INTEGER DEFAULT 0,
	"db_FlashIDAWB"	INTEGER DEFAULT 0,
	"db_FlashIDFeature"	INTEGER DEFAULT 0,
	"db_FlashIDAWBSync"	INTEGER DEFAULT 0,
	"db_FlashIDFlashCali"	INTEGER DEFAULT 0,
	"db_FlashIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_FlashID")
);
CREATE TABLE "db_FlashDevice" (
	"db_FlashDeviceID"	INTEGER NOT NULL UNIQUE,
	"db_FlashDeviceOrder"	INTEGER DEFAULT 0,
	"db_FlashDeviceName"	TEXT UNIQUE,
	"db_FlashDeviceIDAF"	INTEGER DEFAULT 0,
	"db_FlashDeviceIDFlash"	INTEGER DEFAULT 0,
	"db_FlashDeviceIDTone"	INTEGER DEFAULT 0,
	"db_FlashDeviceIDPD"	INTEGER DEFAULT 0,
	"db_FlashDeviceIDAE"	INTEGER DEFAULT 0,
	"db_FlashDeviceIDAWB"	INTEGER DEFAULT 0,
	"db_FlashDeviceIDFeature"	INTEGER DEFAULT 0,
	"db_FlashDeviceIDAWBSync"	INTEGER DEFAULT 0,
	"db_FlashDeviceIDFlashCali"	INTEGER DEFAULT 0,
	"db_FlashDeviceIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_FlashDeviceID")
);
CREATE TABLE "db_Identifier" (
	"db_IdentifierID"	INTEGER NOT NULL UNIQUE,
	"db_IdentifierOrder"	INTEGER DEFAULT 0,
	"db_IdentifierName"	TEXT UNIQUE,
	"db_IdentifierIDAF"	INTEGER DEFAULT 0,
	"db_IdentifierIDFlash"	INTEGER DEFAULT 0,
	"db_IdentifierIDTone"	INTEGER DEFAULT 0,
	"db_IdentifierIDPD"	INTEGER DEFAULT 0,
	"db_IdentifierIDAE"	INTEGER DEFAULT 0,
	"db_IdentifierIDAWB"	INTEGER DEFAULT 0,
	"db_IdentifierIDFeature"	INTEGER DEFAULT 0,
	"db_IdentifierIDAWBSync"	INTEGER DEFAULT 0,
	"db_IdentifierIDFlashCali"	INTEGER DEFAULT 0,
	"db_IdentifierIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_IdentifierID")
);
CREATE TABLE "db_Latency" (
	"db_LatencyID"	INTEGER NOT NULL UNIQUE,
	"db_LatencyOrder"	INTEGER DEFAULT 0,
	"db_LatencyName"	TEXT UNIQUE,
	"db_LatencyIDAF"	INTEGER DEFAULT 0,
	"db_LatencyIDFlash"	INTEGER DEFAULT 0,
	"db_LatencyIDTone"	INTEGER DEFAULT 0,
	"db_LatencyIDPD"	INTEGER DEFAULT 0,
	"db_LatencyIDAE"	INTEGER DEFAULT 0,
	"db_LatencyIDAWB"	INTEGER DEFAULT 0,
	"db_LatencyIDFeature"	INTEGER DEFAULT 0,
	"db_LatencyIDAWBSync"	INTEGER DEFAULT 0,
	"db_LatencyIDFlashCali"	INTEGER DEFAULT 0,
	"db_LatencyIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_LatencyID")
);
CREATE TABLE "db_Project" (
	"db_ProjectID"	INTEGER NOT NULL UNIQUE,
	"db_ProjectOrder"	INTEGER DEFAULT 0,
	"db_ProjectName"	TEXT UNIQUE,
	"db_ProjectIDAF"	INTEGER DEFAULT 0,
	"db_ProjectIDFlash"	INTEGER DEFAULT 0,
	"db_ProjectIDTone"	INTEGER DEFAULT 0,
	"db_ProjectIDPD"	INTEGER DEFAULT 0,
	"db_ProjectIDAE"	INTEGER DEFAULT 0,
	"db_ProjectIDAWB"	INTEGER DEFAULT 0,
	"db_ProjectIDFeature"	INTEGER DEFAULT 0,
	"db_ProjectIDAWBSync"	INTEGER DEFAULT 0,
	"db_ProjectIDFlashCali"	INTEGER DEFAULT 0,
	"db_ProjectIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_ProjectID")
);
CREATE TABLE "db_Sensor" (
	"db_SensorID"	INTEGER NOT NULL UNIQUE,
	"db_SensorOrder"	INTEGER DEFAULT 0,
	"db_SensorName"	TEXT UNIQUE,
	"db_SensorIDAF"	INTEGER DEFAULT 0,
	"db_SensorIDFlash"	INTEGER DEFAULT 0,
	"db_SensorIDTone"	INTEGER DEFAULT 0,
	"db_SensorIDPD"	INTEGER DEFAULT 0,
	"db_SensorIDAE"	INTEGER DEFAULT 0,
	"db_SensorIDAWB"	INTEGER DEFAULT 0,
	"db_SensorIDFeature"	INTEGER DEFAULT 0,
	"db_SensorIDAWBSync"	INTEGER DEFAULT 0,
	"db_SensorIDFlashCali"	INTEGER DEFAULT 0,
	"db_SensorIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_SensorID")
);
CREATE TABLE "db_SensorFeature" (
	"db_SensorFeatureID"	INTEGER NOT NULL UNIQUE,
	"db_SensorFeatureOrder"	INTEGER DEFAULT 0,
	"db_SensorFeatureName"	TEXT UNIQUE,
	"db_SensorFeatureIDAF"	INTEGER DEFAULT 0,
	"db_SensorFeatureIDFlash"	INTEGER DEFAULT 0,
	"db_SensorFeatureIDTone"	INTEGER DEFAULT 0,
	"db_SensorFeatureIDPD"	INTEGER DEFAULT 0,
	"db_SensorFeatureIDAE"	INTEGER DEFAULT 0,
	"db_SensorFeatureIDAWB"	INTEGER DEFAULT 0,
	"db_SensorFeatureIDFeature"	INTEGER DEFAULT 0,
	"db_SensorFeatureIDAWBSync"	INTEGER DEFAULT 0,
	"db_SensorFeatureIDFlashCali"	INTEGER DEFAULT 0,
	"db_SensorFeatureIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_SensorFeatureID")
);
CREATE TABLE "db_SensorMode" (
	"db_SensorModeID"	INTEGER NOT NULL UNIQUE,
	"db_SensorModeOrder"	INTEGER DEFAULT 0,
	"db_SensorModeName"	TEXT UNIQUE,
	"db_SensorModeIDAF"	INTEGER DEFAULT 0,
	"db_SensorModeIDFlash"	INTEGER DEFAULT 0,
	"db_SensorModeIDTone"	INTEGER DEFAULT 0,
	"db_SensorModeIDPD"	INTEGER DEFAULT 0,
	"db_SensorModeIDAE"	INTEGER DEFAULT 0,
	"db_SensorModeIDAWB"	INTEGER DEFAULT 0,
	"db_SensorModeIDFeature"	INTEGER DEFAULT 0,
	"db_SensorModeIDAWBSync"	INTEGER DEFAULT 0,
	"db_SensorModeIDFlashCali"	INTEGER DEFAULT 0,
	"db_SensorModeIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_SensorModeID")
);
CREATE TABLE "db_Standard" (
	"db_StandardID"	INTEGER NOT NULL UNIQUE,
	"db_StandardOrder"	INTEGER DEFAULT 0,
	"db_StandardName"	TEXT UNIQUE,
	"db_StandardIDAF"	INTEGER DEFAULT 0,
	"db_StandardIDFlash"	INTEGER DEFAULT 0,
	"db_StandardIDTone"	INTEGER DEFAULT 0,
	"db_StandardIDPD"	INTEGER DEFAULT 0,
	"db_StandardIDAE"	INTEGER DEFAULT 0,
	"db_StandardIDAWB"	INTEGER DEFAULT 0,
	"db_StandardIDFeature"	INTEGER DEFAULT 0,
	"db_StandardIDAWBSync"	INTEGER DEFAULT 0,
	"db_StandardIDFlashCali"	INTEGER DEFAULT 0,
	"db_StandardIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_StandardID")
);
CREATE TABLE "db_YUVSize" (
	"db_YUVSizeID"	INTEGER NOT NULL UNIQUE,
	"db_YUVSizeOrder"	INTEGER DEFAULT 0,
	"db_YUVSizeName"	TEXT UNIQUE,
	"db_YUVSizeIDAF"	INTEGER DEFAULT 0,
	"db_YUVSizeIDFlash"	INTEGER DEFAULT 0,
	"db_YUVSizeIDTone"	INTEGER DEFAULT 0,
	"db_YUVSizeIDPD"	INTEGER DEFAULT 0,
	"db_YUVSizeIDAE"	INTEGER DEFAULT 0,
	"db_YUVSizeIDAWB"	INTEGER DEFAULT 0,
	"db_YUVSizeIDYUVSize"	INTEGER DEFAULT 0,
	"db_YUVSizeIDAWBSync"	INTEGER DEFAULT 0,
	"db_YUVSizeIDFlashCali"	INTEGER DEFAULT 0,
	"db_YUVSizeIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_YUVSizeID")
);
CREATE TABLE "db_Zoom" (
	"db_ZoomID"	INTEGER NOT NULL UNIQUE,
	"db_ZoomOrder"	INTEGER DEFAULT 0,
	"db_ZoomName"	TEXT UNIQUE,
	"db_ZoomIDAF"	INTEGER DEFAULT 0,
	"db_ZoomIDFlash"	INTEGER DEFAULT 0,
	"db_ZoomIDTone"	INTEGER DEFAULT 0,
	"db_ZoomIDPD"	INTEGER DEFAULT 0,
	"db_ZoomIDAE"	INTEGER DEFAULT 0,
	"db_ZoomIDAWB"	INTEGER DEFAULT 0,
	"db_ZoomIDZoom"	INTEGER DEFAULT 0,
	"db_ZoomIDAWBSync"	INTEGER DEFAULT 0,
	"db_ZoomIDFlashCali"	INTEGER DEFAULT 0,
	"db_ZoomIDPipeline"	INTEGER DEFAULT 0,
	PRIMARY KEY("db_ZoomID")
);
CREATE TABLE "feature_ParamMap" (
	"feature_ParamMapID"	INTEGER NOT NULL UNIQUE,
	"db_CustomIDFeature"	INTEGER DEFAULT 0,
	"db_ProjectIDFeature"	INTEGER DEFAULT 0,
	"db_SensorIDFeature"	INTEGER DEFAULT 0,
	"db_ActionIDFeature"	INTEGER DEFAULT 0,
	"db_SensorModeIDFeature"	INTEGER DEFAULT 0,
	"db_AppIDFeature"	INTEGER DEFAULT 0,
	"db_CameraModuleIDFeature"	INTEGER DEFAULT 0,
	"db_SensorFeatureIDFeature"	INTEGER DEFAULT 0,
	"db_CustomFeatureIDFeature"	INTEGER DEFAULT 0,
	"db_AppSizeIDFeature"	INTEGER DEFAULT 0,
	"feature_ParamID"	INTEGER DEFAULT 0,
	PRIMARY KEY("feature_ParamMapID")
);
CREATE TABLE "flash_ParamMap" (
	"flash_ParamMapID"	INTEGER NOT NULL UNIQUE,
	"db_CustomIDFlash"	INTEGER DEFAULT 0,
	"db_ProjectIDFlash"	INTEGER DEFAULT 0,
	"db_SensorIDFlash"	INTEGER DEFAULT 0,
	"db_ActionIDFlash"	INTEGER DEFAULT 0,
	"db_SensorModeIDFlash"	INTEGER DEFAULT 0,
	"db_AppIDFlash"	INTEGER DEFAULT 0,
	"db_FlashDeviceIDFlash"	INTEGER DEFAULT 0,
	"db_CameraModuleIDFlash"	INTEGER DEFAULT 0,
	"flash_groupaetuning_ParamID"	INTEGER DEFAULT 0,
	"flash_groupaedualtuning_ParamID"	INTEGER DEFAULT 0,
	"flash_groupaeenglevel_ParamID"	INTEGER DEFAULT 0,
	"flash_groupaeenglevel_ParamID_LT"	INTEGER DEFAULT 0,
	"flash_groupawb_ParamID"	INTEGER DEFAULT 0,
	"flash_groupflowtuning_ParamID"	INTEGER DEFAULT 0,
	PRIMARY KEY("flash_ParamMapID")
);
CREATE TABLE "flashcali_ParamMap" (
	"flashcali_ParamMapID"	INTEGER NOT NULL UNIQUE,
	"db_CustomIDFlashCali"	INTEGER DEFAULT 0,
	"db_ProjectIDFlashCali"	INTEGER DEFAULT 0,
	"db_SensorIDFlashCali"	INTEGER DEFAULT 0,
	"db_ActionIDFlashCali"	INTEGER DEFAULT 0,
	"db_SensorModeIDFlashCali"	INTEGER DEFAULT 0,
	"db_AppIDFlashCali"	INTEGER DEFAULT 0,
	"db_FlashDeviceIDFlashCali"	INTEGER DEFAULT 0,
	"db_CameraModuleIDFlashCali"	INTEGER DEFAULT 0,
	"flashcali_groupcalibration_ParamID"	INTEGER DEFAULT 0,
	"flashcali_groupcalibration_ParamID_Default"	INTEGER DEFAULT 0,
	PRIMARY KEY("flashcali_ParamMapID")
);
CREATE TABLE "info_TableInfo" (
	"info_TableInfoID"	INTEGER NOT NULL UNIQUE,
	"tableName"	TEXT UNIQUE,
	"idOffset"	INTEGER DEFAULT 0,
	"isATMsStaticKey"	INTEGER DEFAULT 0,
	PRIMARY KEY("info_TableInfoID")
);
CREATE TABLE "key_CT" (
	"key_CTID"	INTEGER NOT NULL UNIQUE,
	"key_CTOrder"	INTEGER DEFAULT 0,
	"key_CTName"	TEXT UNIQUE,
	PRIMARY KEY("key_CTID")
);
CREATE TABLE "key_DR" (
	"key_DRID"	INTEGER NOT NULL UNIQUE,
	"key_DROrder"	INTEGER DEFAULT 0,
	"key_DRName"	TEXT UNIQUE,
	PRIMARY KEY("key_DRID")
);
CREATE TABLE "key_FaceDetection" (
	"key_FaceDetectionID"	INTEGER NOT NULL UNIQUE,
	"key_FaceDetectionOrder"	INTEGER DEFAULT 0,
	"key_FaceDetectionName"	TEXT UNIQUE,
	PRIMARY KEY("key_FaceDetectionID")
);
CREATE TABLE "key_ISO" (
	"key_ISOID"	INTEGER NOT NULL UNIQUE,
	"key_ISOOrder"	INTEGER DEFAULT 0,
	"key_ISOName"	TEXT UNIQUE,
	PRIMARY KEY("key_ISOID")
);
CREATE TABLE "key_AVGY" (
	"key_AVGYID"	INTEGER NOT NULL UNIQUE,
	"key_AVGYOrder"	INTEGER DEFAULT 0,
	"key_AVGYName"	TEXT UNIQUE,
	PRIMARY KEY("key_AVGYID")
);
CREATE TABLE "key_LV" (
	"key_LVID"	INTEGER NOT NULL UNIQUE,
	"key_LVOrder"	INTEGER DEFAULT 0,
	"key_LVName"	TEXT UNIQUE,
	PRIMARY KEY("key_LVID")
);
CREATE TABLE "key_Ratio" (
	"key_RatioID"	INTEGER NOT NULL UNIQUE,
	"key_RatioOrder"	INTEGER DEFAULT 0,
	"key_RatioName"	TEXT UNIQUE,
	PRIMARY KEY("key_RatioID")
);
CREATE TABLE "key_Stage" (
	"key_StageID"	INTEGER NOT NULL UNIQUE,
	"key_StageOrder"	INTEGER DEFAULT 0,
	"key_StageName"	TEXT UNIQUE,
	PRIMARY KEY("key_StageID")
);
CREATE TABLE "key_ToneGain" (
	"key_ToneGainID"	INTEGER NOT NULL UNIQUE,
	"key_ToneGainOrder"	INTEGER DEFAULT 0,
	"key_ToneGainName"	TEXT UNIQUE,
	PRIMARY KEY("key_ToneGainID")
);
CREATE TABLE "key_Tripod" (
	"key_TripodID"	INTEGER NOT NULL UNIQUE,
	"key_TripodOrder"	INTEGER DEFAULT 0,
	"key_TripodName"	TEXT UNIQUE,
	PRIMARY KEY("key_TripodID")
);
CREATE TABLE "pd_ParamMap" (
	"pd_ParamMapID"	INTEGER NOT NULL UNIQUE,
	"db_CustomIDPD"	INTEGER DEFAULT 0,
	"db_ProjectIDPD"	INTEGER DEFAULT 0,
	"db_SensorIDPD"	INTEGER DEFAULT 0,
	"db_ActionIDPD"	INTEGER DEFAULT 0,
	"db_SensorModeIDPD"	INTEGER DEFAULT 0,
	"db_AppIDPD"	INTEGER DEFAULT 0,
	"db_CameraModuleIDPD"	INTEGER DEFAULT 0,
	"pd_ParamID"	INTEGER DEFAULT 0,
	PRIMARY KEY("pd_ParamMapID")
);
CREATE TABLE "pipeline_ParamMap" (
	"pipeline_ParamMapID"	INTEGER NOT NULL UNIQUE,
	"db_CustomIDPipeline"	INTEGER DEFAULT 0,
	"db_ProjectIDPipeline"	INTEGER DEFAULT 0,
	"db_SensorIDPipeline"	INTEGER DEFAULT 0,
	"db_ActionIDPipeline"	INTEGER DEFAULT 0,
	"db_SensorModeIDPipeline"	INTEGER DEFAULT 0,
	"db_AppIDPipeline"	INTEGER DEFAULT 0,
	"db_FeatureIDPipeline"	INTEGER DEFAULT 0,
	"db_AppSizeIDPipeline"	INTEGER DEFAULT 0,
	"db_FPSIDPipeline"	INTEGER DEFAULT 0,
	"db_LatencyIDPipeline"	INTEGER DEFAULT 0,
	"db_CameraModuleIDPipeline"	INTEGER DEFAULT 0,
	"pipeline_groupaitracking_ParamID"	INTEGER DEFAULT 0,
	"pipeline_groupmcnr_ParamID"	INTEGER DEFAULT 0,
	PRIMARY KEY("pipeline_ParamMapID")
);
CREATE TABLE "tone_ParamMap" (
	"tone_ParamMapID"	INTEGER NOT NULL UNIQUE,
	"db_SensorIDTone"	INTEGER DEFAULT 0,
	"db_AppIDTone"	INTEGER DEFAULT 0,
	"db_ActionIDTone"	INTEGER DEFAULT 0,
	"db_FlashIDTone"	INTEGER DEFAULT 0,
	"db_ProjectIDTone"	INTEGER DEFAULT 0,
	"db_FeatureIDTone"	INTEGER DEFAULT 0,
	"db_SensorFeatureIDTone"	INTEGER DEFAULT 0,
	"db_CustomFeatureIDTone"	INTEGER DEFAULT 0,
	"db_CustomIDTone"	INTEGER DEFAULT 0,
	"db_CameraModuleIDTone"	INTEGER DEFAULT 0,
	"tone_ParamID"	INTEGER DEFAULT 0,
	PRIMARY KEY("tone_ParamMapID")
);
CREATE UNIQUE INDEX "index_af_ParamMap" ON "af_ParamMap" (
	"db_CustomIDAF"	ASC,
	"db_ProjectIDAF"	ASC,
	"db_SensorIDAF"	ASC,
	"db_ActionIDAF"	ASC,
	"db_SensorModeIDAF"	ASC,
	"db_AppIDAF"	ASC,
	"db_CameraModuleIDAF"	ASC
);
CREATE UNIQUE INDEX "index_ae_ParamMap" ON "ae_ParamMap" (
	"db_SensorIDAE"	ASC,
	"db_AppIDAE"	ASC,
	"db_ActionIDAE"	ASC,
	"db_FlashIDAE"	ASC,
	"db_ProjectIDAE"	ASC,
	"db_FeatureIDAE"	ASC,
	"db_SensorFeatureIDAE"	ASC,
	"db_CustomFeatureIDAE"	ASC,
	"db_CustomIDAE"	ASC,
	"db_SensorModeIDAE"	ASC,
	"db_FPSIDAE"	ASC,
	"db_CameraModuleIDAE"	ASC
);
CREATE UNIQUE INDEX "index_feature_ParamMap" ON "feature_ParamMap" (
	"db_CustomIDFeature"	ASC,
	"db_ProjectIDFeature"	ASC,
	"db_SensorIDFeature"	ASC,
	"db_ActionIDFeature"	ASC,
	"db_SensorModeIDFeature"	ASC,
	"db_AppIDFeature"	ASC,
	"db_CameraModuleIDFeature"	ASC,
	"db_SensorFeatureIDFeature"	ASC,
	"db_CustomFeatureIDFeature"	ASC,
	"db_AppSizeIDFeature"	ASC
);
CREATE UNIQUE INDEX "index_awb_ParamMap" ON "awb_ParamMap" (
	"db_CustomIDAWB"	ASC,
	"db_ProjectIDAWB"	ASC,
	"db_SensorIDAWB"	ASC,
	"db_ActionIDAWB"	ASC,
	"db_SensorModeIDAWB"	ASC,
	"db_AppIDAWB"	ASC,
	"db_CameraModuleIDAWB"	ASC,
	"db_SensorFeatureIDAWB"	ASC,
	"db_CustomFeatureIDAWB"	ASC,
    "db_FeatureIDAWB"	ASC
);
CREATE UNIQUE INDEX "index_flash_ParamMap" ON "flash_ParamMap" (
	"db_CustomIDFlash"	ASC,
	"db_ProjectIDFlash"	ASC,
	"db_SensorIDFlash"	ASC,
	"db_ActionIDFlash"	ASC,
	"db_SensorModeIDFlash"	ASC,
	"db_AppIDFlash"	ASC,
	"db_FlashDeviceIDFlash"	ASC,
	"db_CameraModuleIDFlash"	ASC
);
CREATE UNIQUE INDEX "index_flashcali_ParamMap" ON "flashcali_ParamMap" (
	"db_CustomIDFlashCali"	ASC,
	"db_ProjectIDFlashCali"	ASC,
	"db_SensorIDFlashCali"	ASC,
	"db_ActionIDFlashCali"	ASC,
	"db_SensorModeIDFlashCali"	ASC,
	"db_AppIDFlashCali"	ASC,
	"db_FlashDeviceIDFlashCali"	ASC,
	"db_CameraModuleIDFlashCali"	ASC
);
CREATE UNIQUE INDEX "index_pd_ParamMap" ON "pd_ParamMap" (
	"db_CustomIDPD"	ASC,
	"db_ProjectIDPD"	ASC,
	"db_SensorIDPD"	ASC,
	"db_ActionIDPD"	ASC,
	"db_SensorModeIDPD"	ASC,
	"db_AppIDPD"	ASC,
	"db_CameraModuleIDPD"	ASC
);
CREATE UNIQUE INDEX "index_pipeline_ParamMap" ON "pipeline_ParamMap" (
	"db_CustomIDPipeline"	ASC,
	"db_ProjectIDPipeline"	ASC,
	"db_SensorIDPipeline"	ASC,
	"db_ActionIDPipeline"	ASC,
	"db_SensorModeIDPipeline"	ASC,
	"db_AppIDPipeline"	ASC,
	"db_FeatureIDPipeline"	ASC,
	"db_AppSizeIDPipeline"	ASC,
	"db_FPSIDPipeline"	ASC,
	"db_LatencyIDPipeline"	ASC,
	"db_CameraModuleIDPipeline"	ASC
);
CREATE UNIQUE INDEX "index_tone_ParamMap" ON "tone_ParamMap" (
	"db_SensorIDTone"	ASC,
	"db_AppIDTone"	ASC,
	"db_ActionIDTone"	ASC,
	"db_FlashIDTone"	ASC,
	"db_ProjectIDTone"	ASC,
	"db_FeatureIDTone"	ASC,
	"db_SensorFeatureIDTone"	ASC,
	"db_CustomFeatureIDTone"	ASC,
	"db_CustomIDTone"	ASC,
	"db_CameraModuleIDTone"	ASC
);
COMMIT;
