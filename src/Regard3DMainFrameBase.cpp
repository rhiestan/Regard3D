///////////////////////////////////////////////////////////////////////////
// C++ code generated with wxFormBuilder (version 3.10.1-0-g8feb16b3)
// http://www.wxformbuilder.org/
//
// PLEASE DO *NOT* EDIT THIS FILE!
///////////////////////////////////////////////////////////////////////////

#include "CommonIncludes.h"

#include "Regard3DMainFrameBase.h"

///////////////////////////////////////////////////////////////////////////

BEGIN_EVENT_TABLE( Regard3DMainFrameBase, wxFrame )
	EVT_CLOSE( Regard3DMainFrameBase::_wxFB_OnMainFrameClose )
	EVT_IDLE( Regard3DMainFrameBase::_wxFB_OnMainFrameIdle )
	EVT_MENU( ID_NEWPROJECTMENUITEM, Regard3DMainFrameBase::_wxFB_OnNewProject )
	EVT_MENU( ID_OPENPROJECTMENUITEM, Regard3DMainFrameBase::_wxFB_OnOpenProject )
	EVT_MENU( ID_CLOSEPROJECTMENUITEM, Regard3DMainFrameBase::_wxFB_OnCloseProject )
	EVT_MENU( wxID_EXIT, Regard3DMainFrameBase::_wxFB_OnMainFrameExitMenuItem )
	EVT_MENU( ID_PROPERTIESMENUITEM, Regard3DMainFrameBase::_wxFB_OnPropertiesMenuItem )
	EVT_MENU( ID_EDITUSERCAMERADBMENUITEM, Regard3DMainFrameBase::_wxFB_OnEditUserCameraDBMenuSelection )
	EVT_MENU( ID_VIEWCONSOLEOUTPUTFRAMEMENUITEM, Regard3DMainFrameBase::_wxFB_OnViewConsoleOutputFrameMenuItem )
	EVT_UPDATE_UI( ID_VIEWCONSOLEOUTPUTFRAMEMENUITEM, Regard3DMainFrameBase::_wxFB_OnViewConsoleOutputFrameUpdate )
	EVT_MENU( wxID_ABOUT, Regard3DMainFrameBase::_wxFB_OnAboutMenuItem )
	EVT_TREE_ITEM_ACTIVATED( ID_PROJECTTREECTRL, Regard3DMainFrameBase::_wxFB_OnProjectTreeItemActivated )
	EVT_TREE_ITEM_MENU( ID_PROJECTTREECTRL, Regard3DMainFrameBase::_wxFB_OnProjectTreeItemMenu )
	EVT_TREE_SEL_CHANGED( ID_PROJECTTREECTRL, Regard3DMainFrameBase::_wxFB_OnProjectTreeSelChanged )
	EVT_TREE_SEL_CHANGING( ID_PROJECTTREECTRL, Regard3DMainFrameBase::_wxFB_OnProjectTreeSelChanging )
	EVT_BUTTON( ID_PROJECTADDPICTURESETBUTTON, Regard3DMainFrameBase::_wxFB_OnProjectAddPictureSetButton )
	EVT_BUTTON( ID_PICTURESETCOMPUTEMATCHESBUTTON, Regard3DMainFrameBase::_wxFB_OnPictureSetComputeMatchesButton )
	EVT_BUTTON( ID_EDITPICTURESETBUTTON, Regard3DMainFrameBase::_wxFB_OnEditPictureSetButton )
	EVT_BUTTON( ID_CLONEPICTURESETBUTTON, Regard3DMainFrameBase::_wxFB_OnClonePictureSetButton )
	EVT_BUTTON( ID_PROJECTDELETEPICTURESETBUTTON, Regard3DMainFrameBase::_wxFB_OnProjectDeletePictureSetButton )
	EVT_BUTTON( ID_SHOWMATCHINGRESULTSBUTTON, Regard3DMainFrameBase::_wxFB_OnShowMatchingResultsButton )
	EVT_BUTTON( ID_TRIANGULATIONBUTTON, Regard3DMainFrameBase::_wxFB_OnTriangulationButton )
	EVT_BUTTON( ID_PROJECTDELETECOMPUTEMATCHESBUTTON, Regard3DMainFrameBase::_wxFB_OnProjectDeleteComputeMatchesButton )
	EVT_BUTTON( ID_CREATEDENSEPOINTCLOUDBUTTON, Regard3DMainFrameBase::_wxFB_OnCreateDensePointcloudButton )
	EVT_BUTTON( ID_SHOWTRIANGULATEDPOINTS, Regard3DMainFrameBase::_wxFB_OnShowTriangulatedPoints )
	EVT_BUTTON( ID_EXPORTTRIANGULATIONTOEXTERNALMVSBUTTON, Regard3DMainFrameBase::_wxFB_OnExportTriangulationToExternalMVSButton )
	EVT_BUTTON( ID_PROJECTDELETETRIANGULATIONBUTTON, Regard3DMainFrameBase::_wxFB_OnProjectDeleteTriangulationButton )
	EVT_BUTTON( ID_CREATESURFACEBUTTON, Regard3DMainFrameBase::_wxFB_OnCreateSurfaceButton )
	EVT_BUTTON( ID_SHOWDENSEPOINTCLOUDBUTTON, Regard3DMainFrameBase::_wxFB_OnShowDensePointCloudButton )
	EVT_BUTTON( ID_EXPORTDENSIFICATIONBUTTON, Regard3DMainFrameBase::_wxFB_OnExportDensificationButton )
	EVT_BUTTON( ID_EXPORTDENSIFICATIONTOMESHLABBUTTON, Regard3DMainFrameBase::_wxFB_OnExportDensificationToMeshLabButton )
	EVT_BUTTON( ID_PPROJECTDELETEDENSIFICATIONBUTTON_, Regard3DMainFrameBase::_wxFB_OnProjectDeleteDensificationButton )
	EVT_BUTTON( ID_SHOWSURFACEBUTTON, Regard3DMainFrameBase::_wxFB_OnShowSurfaceButton )
	EVT_BUTTON( ID_EXPORTSURFACEBUTTON, Regard3DMainFrameBase::_wxFB_OnExportSurfaceButton )
	EVT_BUTTON( ID_DELETESURFACEBUTTON, Regard3DMainFrameBase::_wxFB_OnDeleteSurfaceButton )
	EVT_CHECKBOX( ID_SHOWTRACKBALLCHECKBOX, Regard3DMainFrameBase::_wxFB_OnShowTrackballCheckBox )
	EVT_COMMAND_SCROLL( ID_POINTSIZESLIDER, Regard3DMainFrameBase::_wxFB_OnPointSizeScroll )
	EVT_CHECKBOX( ID_SHOWTEXTURECHECKBOX, Regard3DMainFrameBase::_wxFB_OnShowTextureCheckBox )
	EVT_CHECKBOX( ID_ENABLELIGHTINGCHECKBOX, Regard3DMainFrameBase::_wxFB_OnEnableLightingCheckBox )
	EVT_RADIOBOX( ID_POLYGONMODERADIOBOX, Regard3DMainFrameBase::_wxFB_OnPolygonModeRadioBox )
	EVT_RADIOBOX( ID_SHADINGMODELRADIOBOX, Regard3DMainFrameBase::_wxFB_OnShadingModelRadioBox )
	EVT_BUTTON( ID_RESETVIEWBUTTON, Regard3DMainFrameBase::_wxFB_OnResetViewButton )
END_EVENT_TABLE()

Regard3DMainFrameBase::Regard3DMainFrameBase( wxWindow* parent, wxWindowID id, const wxString& title, const wxPoint& pos, const wxSize& size, long style ) : wxFrame( parent, id, title, pos, size, style )
{
	this->SetSizeHints( wxSize( 200,200 ), wxDefaultSize );

	pMainFrameMenuBar_ = new wxMenuBar( 0 );
	pFileMenu_ = new wxMenu();
	wxMenuItem* pNewProjectMenuItem_;
	pNewProjectMenuItem_ = new wxMenuItem( pFileMenu_, ID_NEWPROJECTMENUITEM, wxString( wxT("New Project...") ) , wxEmptyString, wxITEM_NORMAL );
	pFileMenu_->Append( pNewProjectMenuItem_ );

	wxMenuItem* pOpenProjectMenuItem_;
	pOpenProjectMenuItem_ = new wxMenuItem( pFileMenu_, ID_OPENPROJECTMENUITEM, wxString( wxT("Open Project...") ) , wxEmptyString, wxITEM_NORMAL );
	pFileMenu_->Append( pOpenProjectMenuItem_ );

	wxMenuItem* pCloseProjectMenuItem_;
	pCloseProjectMenuItem_ = new wxMenuItem( pFileMenu_, ID_CLOSEPROJECTMENUITEM, wxString( wxT("Close Project") ) , wxEmptyString, wxITEM_NORMAL );
	pFileMenu_->Append( pCloseProjectMenuItem_ );

	wxMenuItem* pExitMenuItem_;
	pExitMenuItem_ = new wxMenuItem( pFileMenu_, wxID_EXIT, wxString( wxT("Exit") ) , wxEmptyString, wxITEM_NORMAL );
	pFileMenu_->Append( pExitMenuItem_ );

	pMainFrameMenuBar_->Append( pFileMenu_, wxT("File") );

	pOptionsMenu_ = new wxMenu();
	wxMenuItem* pPropertiesMenuItem_;
	pPropertiesMenuItem_ = new wxMenuItem( pOptionsMenu_, ID_PROPERTIESMENUITEM, wxString( wxT("Properties...") ) , wxEmptyString, wxITEM_NORMAL );
	pOptionsMenu_->Append( pPropertiesMenuItem_ );

	wxMenuItem* pEditUserCameraDBMenuItem_;
	pEditUserCameraDBMenuItem_ = new wxMenuItem( pOptionsMenu_, ID_EDITUSERCAMERADBMENUITEM, wxString( wxT("Edit User Camera DB...") ) , wxEmptyString, wxITEM_NORMAL );
	pOptionsMenu_->Append( pEditUserCameraDBMenuItem_ );

	pMainFrameMenuBar_->Append( pOptionsMenu_, wxT("Options") );

	pViewMenu_ = new wxMenu();
	pViewConsoleOutputFrameMenuItem_ = new wxMenuItem( pViewMenu_, ID_VIEWCONSOLEOUTPUTFRAMEMENUITEM, wxString( wxT("Console output") ) , wxEmptyString, wxITEM_CHECK );
	pViewMenu_->Append( pViewConsoleOutputFrameMenuItem_ );

	pMainFrameMenuBar_->Append( pViewMenu_, wxT("View") );

	pHelpMenu_ = new wxMenu();
	wxMenuItem* pAboutMenuItem_;
	pAboutMenuItem_ = new wxMenuItem( pHelpMenu_, wxID_ABOUT, wxString( wxT("About") ) , wxEmptyString, wxITEM_NORMAL );
	pHelpMenu_->Append( pAboutMenuItem_ );

	pMainFrameMenuBar_->Append( pHelpMenu_, wxT("Help") );

	this->SetMenuBar( pMainFrameMenuBar_ );

	pMainFrameToolBar_ = this->CreateToolBar( wxTB_HORIZONTAL, ID_MAINFRAMETOOLBAR );
	pMainFrameToolBar_->Realize();

	wxBoxSizer* pMainFrameBoxSizer_;
	pMainFrameBoxSizer_ = new wxBoxSizer( wxVERTICAL );

	wxBoxSizer* bSizer28;
	bSizer28 = new wxBoxSizer( wxHORIZONTAL );

	pMainSplitter_ = new wxSplitterWindow( this, ID_MAINSPLITTER, wxDefaultPosition, wxDefaultSize, wxSP_3D );
	pMainSplitter_->Connect( wxEVT_IDLE, wxIdleEventHandler( Regard3DMainFrameBase::pMainSplitter_OnIdle ), NULL, this );
	pMainSplitter_->SetMinimumPaneSize( 100 );

	pMainSplitterLeftPanel_ = new wxPanel( pMainSplitter_, ID_MAINSPLITTERLEFTPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	pMainSplitterLeftPanel_->SetMinSize( wxSize( 150,-1 ) );

	wxBoxSizer* bSizer29;
	bSizer29 = new wxBoxSizer( wxVERTICAL );

	pProjectSplitter_ = new wxSplitterWindow( pMainSplitterLeftPanel_, ID_PROJECTSPLITTER, wxDefaultPosition, wxDefaultSize, wxSP_3D );
	pProjectSplitter_->Connect( wxEVT_IDLE, wxIdleEventHandler( Regard3DMainFrameBase::pProjectSplitter_OnIdle ), NULL, this );
	pProjectSplitter_->SetMinimumPaneSize( 100 );

	m_panel15 = new wxPanel( pProjectSplitter_, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer31;
	bSizer31 = new wxBoxSizer( wxVERTICAL );

	pProjectTreeCtrl_ = new wxTreeCtrl( m_panel15, ID_PROJECTTREECTRL, wxDefaultPosition, wxDefaultSize, wxTR_DEFAULT_STYLE|wxTR_HAS_BUTTONS|wxTR_TWIST_BUTTONS );
	bSizer31->Add( pProjectTreeCtrl_, 1, wxALL|wxEXPAND, 3 );


	m_panel15->SetSizer( bSizer31 );
	m_panel15->Layout();
	bSizer31->Fit( m_panel15 );
	pProjectLowerScrolledWindow_ = new wxScrolledWindow( pProjectSplitter_, ID_PROJECTLOWERSCROLLEDWINDOW, wxDefaultPosition, wxDefaultSize, wxHSCROLL|wxVSCROLL );
	pProjectLowerScrolledWindow_->SetScrollRate( 5, 5 );
	pProjectLowerSizer_ = new wxBoxSizer( wxVERTICAL );

	pProjectProjectSizer_ = new wxBoxSizer( wxVERTICAL );

	wxFlexGridSizer* pProjectDetailsSizer_;
	pProjectDetailsSizer_ = new wxFlexGridSizer( 2, 2, 0, 0 );
	pProjectDetailsSizer_->AddGrowableCol( 1 );
	pProjectDetailsSizer_->SetFlexibleDirection( wxBOTH );
	pProjectDetailsSizer_->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticText112 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Project name:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText112->Wrap( -1 );
	pProjectDetailsSizer_->Add( m_staticText112, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pProjectNameTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_PROJECTNAMETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pProjectDetailsSizer_->Add( pProjectNameTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText122 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Project path:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText122->Wrap( -1 );
	pProjectDetailsSizer_->Add( m_staticText122, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pProjectPathTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_PROJECTPATHTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pProjectDetailsSizer_->Add( pProjectPathTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );


	pProjectProjectSizer_->Add( pProjectDetailsSizer_, 1, wxEXPAND, 5 );

	pProjectAddPictureSetButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_PROJECTADDPICTURESETBUTTON, wxT("Add Picture Set..."), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectProjectSizer_->Add( pProjectAddPictureSetButton_, 0, wxALL, 3 );


	pProjectLowerSizer_->Add( pProjectProjectSizer_, 0, wxEXPAND, 3 );

	pProjectPictureSetSizer_ = new wxBoxSizer( wxVERTICAL );

	wxFlexGridSizer* pPictureSetDetailsSizer_;
	pPictureSetDetailsSizer_ = new wxFlexGridSizer( 3, 2, 0, 0 );
	pPictureSetDetailsSizer_->AddGrowableCol( 1 );
	pPictureSetDetailsSizer_->SetFlexibleDirection( wxBOTH );
	pPictureSetDetailsSizer_->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticText113 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Picture set name:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText113->Wrap( -1 );
	pPictureSetDetailsSizer_->Add( m_staticText113, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pPictureSetNameTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_PICTURESETNAMETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pPictureSetDetailsSizer_->Add( pPictureSetNameTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText123 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Picture set id:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText123->Wrap( -1 );
	pPictureSetDetailsSizer_->Add( m_staticText123, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pPictureSetIdTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_PICTURESETIDTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pPictureSetDetailsSizer_->Add( pPictureSetIdTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText132 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Number of pictures:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText132->Wrap( -1 );
	pPictureSetDetailsSizer_->Add( m_staticText132, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pPictureSetSizeTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_PICTURESETSIZETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pPictureSetDetailsSizer_->Add( pPictureSetSizeTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );


	pProjectPictureSetSizer_->Add( pPictureSetDetailsSizer_, 1, wxEXPAND, 5 );

	pPictureSetComputeMatchesButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_PICTURESETCOMPUTEMATCHESBUTTON, wxT("Compute matches..."), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectPictureSetSizer_->Add( pPictureSetComputeMatchesButton_, 0, wxALL, 3 );

	pEditPictureSetButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_EDITPICTURESETBUTTON, wxT("Edit picture set..."), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectPictureSetSizer_->Add( pEditPictureSetButton_, 0, wxALL, 3 );

	pClonePictureSetButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_CLONEPICTURESETBUTTON, wxT("Clone picture set"), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectPictureSetSizer_->Add( pClonePictureSetButton_, 0, wxALL, 3 );

	pProjectDeletePictureSetButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_PROJECTDELETEPICTURESETBUTTON, wxT("Delete"), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectPictureSetSizer_->Add( pProjectDeletePictureSetButton_, 0, wxALL, 3 );


	pProjectLowerSizer_->Add( pProjectPictureSetSizer_, 0, wxEXPAND, 3 );

	pProjectComputeMatchesSizer_ = new wxBoxSizer( wxVERTICAL );

	wxFlexGridSizer* pComputeMatchesDetailsSizer_;
	pComputeMatchesDetailsSizer_ = new wxFlexGridSizer( 4, 2, 0, 0 );
	pComputeMatchesDetailsSizer_->AddGrowableCol( 1 );
	pComputeMatchesDetailsSizer_->SetFlexibleDirection( wxBOTH );
	pComputeMatchesDetailsSizer_->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticText114 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Matches Id:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText114->Wrap( -1 );
	pComputeMatchesDetailsSizer_->Add( m_staticText114, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pComputeMatchesIdTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_COMPUTEMATCHESIDTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pComputeMatchesDetailsSizer_->Add( pComputeMatchesIdTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText124 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Parameters:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText124->Wrap( -1 );
	pComputeMatchesDetailsSizer_->Add( m_staticText124, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pComputeMatchesParametersTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_COMPUTEMATCHESPARAMETERSTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pComputeMatchesDetailsSizer_->Add( pComputeMatchesParametersTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText133 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Keypoints:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText133->Wrap( -1 );
	pComputeMatchesDetailsSizer_->Add( m_staticText133, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pComputeMatchesResultsTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_COMPUTEMATCHESRESULTSTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pComputeMatchesResultsTextCtrl_->SetToolTip( wxT("Keypoints per image (min/max/avg/median)") );

	pComputeMatchesDetailsSizer_->Add( pComputeMatchesResultsTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText45 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Running time:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText45->Wrap( -1 );
	pComputeMatchesDetailsSizer_->Add( m_staticText45, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pComputeMatchesTimeTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_COMPUTEMATCHESTIMETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pComputeMatchesDetailsSizer_->Add( pComputeMatchesTimeTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );


	pProjectComputeMatchesSizer_->Add( pComputeMatchesDetailsSizer_, 1, wxEXPAND, 5 );

	pShowMatchingResultsButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_SHOWMATCHINGRESULTSBUTTON, wxT("Show matching results..."), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectComputeMatchesSizer_->Add( pShowMatchingResultsButton_, 0, wxALL, 3 );

	pTriangulationButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_TRIANGULATIONBUTTON, wxT("Triangulation..."), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectComputeMatchesSizer_->Add( pTriangulationButton_, 0, wxALL, 3 );

	pProjectDeleteComputeMatchesButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_PROJECTDELETECOMPUTEMATCHESBUTTON, wxT("Delete"), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectComputeMatchesSizer_->Add( pProjectDeleteComputeMatchesButton_, 0, wxALL, 3 );


	pProjectLowerSizer_->Add( pProjectComputeMatchesSizer_, 0, wxEXPAND, 3 );

	pProjectTriangulationSizer_ = new wxBoxSizer( wxVERTICAL );

	wxFlexGridSizer* pTriangulationDetailsSizer_;
	pTriangulationDetailsSizer_ = new wxFlexGridSizer( 6, 2, 0, 0 );
	pTriangulationDetailsSizer_->AddGrowableCol( 1 );
	pTriangulationDetailsSizer_->SetFlexibleDirection( wxBOTH );
	pTriangulationDetailsSizer_->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticText111 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Triangulation Id:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText111->Wrap( -1 );
	pTriangulationDetailsSizer_->Add( m_staticText111, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pTriangulationIdTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_TRIANGULATIONIDTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pTriangulationDetailsSizer_->Add( pTriangulationIdTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText121 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Parameters:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText121->Wrap( -1 );
	pTriangulationDetailsSizer_->Add( m_staticText121, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pTriangulationParametersTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_TRIANGULATIONPARAMETERSTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pTriangulationDetailsSizer_->Add( pTriangulationParametersTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText131 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Cameras:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText131->Wrap( -1 );
	pTriangulationDetailsSizer_->Add( m_staticText131, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pTriangulationCamerasTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_TRIANGULATIONCAMERASTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pTriangulationCamerasTextCtrl_->SetToolTip( wxT("Cameras calibrated/total") );

	pTriangulationDetailsSizer_->Add( pTriangulationCamerasTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText46 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Number of points:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText46->Wrap( -1 );
	pTriangulationDetailsSizer_->Add( m_staticText46, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pTriangulationNumberPointsTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_TRIANGULATIONNUMBERPOINTSTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pTriangulationDetailsSizer_->Add( pTriangulationNumberPointsTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText47 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Residual errors:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText47->Wrap( -1 );
	pTriangulationDetailsSizer_->Add( m_staticText47, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pTriangulationResidualErrorsTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_TRIANGULATIONRESIDUALERRORSTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pTriangulationDetailsSizer_->Add( pTriangulationResidualErrorsTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText48 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Running time:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText48->Wrap( -1 );
	pTriangulationDetailsSizer_->Add( m_staticText48, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pTriangulationTimeTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_TRIANGULATIONTIMETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pTriangulationDetailsSizer_->Add( pTriangulationTimeTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );


	pProjectTriangulationSizer_->Add( pTriangulationDetailsSizer_, 1, wxEXPAND, 5 );

	pCreateDensePointcloudButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_CREATEDENSEPOINTCLOUDBUTTON, wxT("Create dense pointcloud..."), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectTriangulationSizer_->Add( pCreateDensePointcloudButton_, 0, wxALL, 3 );

	pShowTriangulatedPoints_ = new wxButton( pProjectLowerScrolledWindow_, ID_SHOWTRIANGULATEDPOINTS, wxT("Show triangulated points"), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectTriangulationSizer_->Add( pShowTriangulatedPoints_, 0, wxALL, 3 );

	pExportTriangulationToExternalMVSButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_EXPORTTRIANGULATIONTOEXTERNALMVSBUTTON, wxT("Export to external MVS"), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectTriangulationSizer_->Add( pExportTriangulationToExternalMVSButton_, 0, wxALL, 3 );

	pProjectDeleteTriangulationButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_PROJECTDELETETRIANGULATIONBUTTON, wxT("Delete"), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectTriangulationSizer_->Add( pProjectDeleteTriangulationButton_, 0, wxALL, 3 );


	pProjectLowerSizer_->Add( pProjectTriangulationSizer_, 0, wxEXPAND, 3 );

	pProjectDensificationSizer_ = new wxBoxSizer( wxVERTICAL );

	wxFlexGridSizer* pDensificationDetailsSizer_;
	pDensificationDetailsSizer_ = new wxFlexGridSizer( 4, 2, 0, 0 );
	pDensificationDetailsSizer_->AddGrowableCol( 1 );
	pDensificationDetailsSizer_->SetFlexibleDirection( wxBOTH );
	pDensificationDetailsSizer_->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticText35 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Densification Id:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText35->Wrap( -1 );
	pDensificationDetailsSizer_->Add( m_staticText35, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pDensificationIdTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_DENSIFICATIONIDTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pDensificationDetailsSizer_->Add( pDensificationIdTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText36 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Densification type:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText36->Wrap( -1 );
	pDensificationDetailsSizer_->Add( m_staticText36, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pDensificationTypeTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_DENSIFICATIONTYPETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pDensificationDetailsSizer_->Add( pDensificationTypeTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText37 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Parameters:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText37->Wrap( -1 );
	pDensificationDetailsSizer_->Add( m_staticText37, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pDensificationParametersTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_DENSIFICATIONPARAMETERSTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pDensificationDetailsSizer_->Add( pDensificationParametersTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText38 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Running time:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText38->Wrap( -1 );
	pDensificationDetailsSizer_->Add( m_staticText38, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pDensificationRunningTimeTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_DENSIFICATIONRUNNINGTIMETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pDensificationDetailsSizer_->Add( pDensificationRunningTimeTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );


	pProjectDensificationSizer_->Add( pDensificationDetailsSizer_, 1, wxEXPAND, 5 );

	pCreateSurfaceButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_CREATESURFACEBUTTON, wxT("Create Surface..."), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectDensificationSizer_->Add( pCreateSurfaceButton_, 0, wxALL, 3 );

	pShowDensePointCloudButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_SHOWDENSEPOINTCLOUDBUTTON, wxT("Show point cloud"), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectDensificationSizer_->Add( pShowDensePointCloudButton_, 0, wxALL, 3 );

	pExportDensificationButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_EXPORTDENSIFICATIONBUTTON, wxT("Export point cloud"), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectDensificationSizer_->Add( pExportDensificationButton_, 0, wxALL, 3 );

	pExportDensificationToMeshLabButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_EXPORTDENSIFICATIONTOMESHLABBUTTON, wxT("Export scene to MeshLab"), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectDensificationSizer_->Add( pExportDensificationToMeshLabButton_, 0, wxALL, 3 );

	pProjectDeleteDensificationButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_PPROJECTDELETEDENSIFICATIONBUTTON_, wxT("Delete"), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectDensificationSizer_->Add( pProjectDeleteDensificationButton_, 0, wxALL, 3 );


	pProjectLowerSizer_->Add( pProjectDensificationSizer_, 0, wxEXPAND, 5 );

	pProjectSurfaceSizer_ = new wxBoxSizer( wxVERTICAL );

	wxFlexGridSizer* pSurfaceDetailsSizer_;
	pSurfaceDetailsSizer_ = new wxFlexGridSizer( 6, 2, 0, 0 );
	pSurfaceDetailsSizer_->AddGrowableCol( 1 );
	pSurfaceDetailsSizer_->SetFlexibleDirection( wxBOTH );
	pSurfaceDetailsSizer_->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticText461 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Surface Id:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText461->Wrap( -1 );
	pSurfaceDetailsSizer_->Add( m_staticText461, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pSurfaceIdTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_SURFACEIDTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pSurfaceDetailsSizer_->Add( pSurfaceIdTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText471 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Surface type:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText471->Wrap( -1 );
	pSurfaceDetailsSizer_->Add( m_staticText471, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pSurfaceTypeTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_SURFACETYPETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pSurfaceDetailsSizer_->Add( pSurfaceTypeTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText481 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Surface parameters:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText481->Wrap( -1 );
	pSurfaceDetailsSizer_->Add( m_staticText481, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pSurfaceParametersTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_SURFACEPARAMETERSTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pSurfaceDetailsSizer_->Add( pSurfaceParametersTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText49 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Colorization type:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText49->Wrap( -1 );
	pSurfaceDetailsSizer_->Add( m_staticText49, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pSurfaceColorizationTypeTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_SURFACECOLORIZATIONTYPETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pSurfaceDetailsSizer_->Add( pSurfaceColorizationTypeTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText50 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Colorization params:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText50->Wrap( -1 );
	pSurfaceDetailsSizer_->Add( m_staticText50, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pSurfaceColorizationParametersTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_SURFACECOLORIZATIONPARAMETERSTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pSurfaceDetailsSizer_->Add( pSurfaceColorizationParametersTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText51 = new wxStaticText( pProjectLowerScrolledWindow_, wxID_ANY, wxT("Running time:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText51->Wrap( -1 );
	pSurfaceDetailsSizer_->Add( m_staticText51, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pSurfaceRunningTimeTextCtrl_ = new wxTextCtrl( pProjectLowerScrolledWindow_, ID_SURFACERUNNINGTIMETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pSurfaceDetailsSizer_->Add( pSurfaceRunningTimeTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );


	pProjectSurfaceSizer_->Add( pSurfaceDetailsSizer_, 0, wxEXPAND, 3 );

	pShowSurfaceButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_SHOWSURFACEBUTTON, wxT("Show surface"), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectSurfaceSizer_->Add( pShowSurfaceButton_, 0, wxALL, 3 );

	pExportSurfaceButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_EXPORTSURFACEBUTTON, wxT("Export surface"), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectSurfaceSizer_->Add( pExportSurfaceButton_, 0, wxALL, 3 );

	pDeleteSurfaceButton_ = new wxButton( pProjectLowerScrolledWindow_, ID_DELETESURFACEBUTTON, wxT("Delete"), wxDefaultPosition, wxDefaultSize, 0 );
	pProjectSurfaceSizer_->Add( pDeleteSurfaceButton_, 0, wxALL, 3 );


	pProjectLowerSizer_->Add( pProjectSurfaceSizer_, 0, wxEXPAND, 3 );


	pProjectLowerScrolledWindow_->SetSizer( pProjectLowerSizer_ );
	pProjectLowerScrolledWindow_->Layout();
	pProjectLowerSizer_->Fit( pProjectLowerScrolledWindow_ );
	pProjectSplitter_->SplitHorizontally( m_panel15, pProjectLowerScrolledWindow_, 0 );
	bSizer29->Add( pProjectSplitter_, 1, wxEXPAND, 5 );


	pMainSplitterLeftPanel_->SetSizer( bSizer29 );
	pMainSplitterLeftPanel_->Layout();
	bSizer29->Fit( pMainSplitterLeftPanel_ );
	pMainSplitterRightPanel_ = new wxPanel( pMainSplitter_, ID_MAINSPLITTERRIGHTPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer30;
	bSizer30 = new wxBoxSizer( wxVERTICAL );

	wxBoxSizer* bSizer19;
	bSizer19 = new wxBoxSizer( wxHORIZONTAL );

	pOSGGLCanvas_ = new OSGGLCanvas(pMainSplitterRightPanel_, ID_OSGGLCANVAS);
	bSizer19->Add( pOSGGLCanvas_, 1, wxALL|wxEXPAND, 3 );

	wxStaticBoxSizer* sbSizer10;
	sbSizer10 = new wxStaticBoxSizer( new wxStaticBox( pMainSplitterRightPanel_, wxID_ANY, wxT("3D View controls") ), wxVERTICAL );

	pShowTrackballCheckBox_ = new wxCheckBox( sbSizer10->GetStaticBox(), ID_SHOWTRACKBALLCHECKBOX, wxT("Show trackball"), wxDefaultPosition, wxDefaultSize, 0 );
	pShowTrackballCheckBox_->SetValue(true);
	sbSizer10->Add( pShowTrackballCheckBox_, 0, wxALL, 3 );

	wxStaticBoxSizer* sbSizer11;
	sbSizer11 = new wxStaticBoxSizer( new wxStaticBox( sbSizer10->GetStaticBox(), wxID_ANY, wxT("Point size") ), wxVERTICAL );

	pPointSizeSlider_ = new wxSlider( sbSizer11->GetStaticBox(), ID_POINTSIZESLIDER, 1, 0, 10, wxDefaultPosition, wxDefaultSize, wxSL_HORIZONTAL );
	sbSizer11->Add( pPointSizeSlider_, 0, wxALL|wxEXPAND, 3 );

	pPointSizeTextCtrl_ = new wxTextCtrl( sbSizer11->GetStaticBox(), ID_POINTSIZETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	sbSizer11->Add( pPointSizeTextCtrl_, 0, wxALL|wxEXPAND, 3 );


	sbSizer10->Add( sbSizer11, 0, wxEXPAND, 5 );

	pShowTextureCheckBox_ = new wxCheckBox( sbSizer10->GetStaticBox(), ID_SHOWTEXTURECHECKBOX, wxT("Show texture"), wxDefaultPosition, wxDefaultSize, 0 );
	pShowTextureCheckBox_->SetValue(true);
	sbSizer10->Add( pShowTextureCheckBox_, 0, wxALL, 3 );

	pEnableLightingCheckBox_ = new wxCheckBox( sbSizer10->GetStaticBox(), ID_ENABLELIGHTINGCHECKBOX, wxT("Enable lighting"), wxDefaultPosition, wxDefaultSize, 0 );
	pEnableLightingCheckBox_->SetValue(true);
	sbSizer10->Add( pEnableLightingCheckBox_, 0, wxALL, 3 );

	wxString pPolygonModeRadioBox_Choices[] = { wxT("Fill"), wxT("Line"), wxT("Point") };
	int pPolygonModeRadioBox_NChoices = sizeof( pPolygonModeRadioBox_Choices ) / sizeof( wxString );
	pPolygonModeRadioBox_ = new wxRadioBox( sbSizer10->GetStaticBox(), ID_POLYGONMODERADIOBOX, wxT("Polygon mode"), wxDefaultPosition, wxDefaultSize, pPolygonModeRadioBox_NChoices, pPolygonModeRadioBox_Choices, 1, wxRA_SPECIFY_COLS );
	pPolygonModeRadioBox_->SetSelection( 0 );
	sbSizer10->Add( pPolygonModeRadioBox_, 0, wxALL|wxEXPAND, 3 );

	wxString pShadingModelRadioBox_Choices[] = { wxT("Smooth"), wxT("Flat") };
	int pShadingModelRadioBox_NChoices = sizeof( pShadingModelRadioBox_Choices ) / sizeof( wxString );
	pShadingModelRadioBox_ = new wxRadioBox( sbSizer10->GetStaticBox(), ID_SHADINGMODELRADIOBOX, wxT("Shading model"), wxDefaultPosition, wxDefaultSize, pShadingModelRadioBox_NChoices, pShadingModelRadioBox_Choices, 1, wxRA_SPECIFY_COLS );
	pShadingModelRadioBox_->SetSelection( 0 );
	sbSizer10->Add( pShadingModelRadioBox_, 0, wxALL|wxEXPAND, 3 );

	pResetViewButton_ = new wxButton( sbSizer10->GetStaticBox(), ID_RESETVIEWBUTTON, wxT("Reset orientation"), wxDefaultPosition, wxDefaultSize, 0 );
	sbSizer10->Add( pResetViewButton_, 0, wxALL|wxEXPAND, 3 );


	bSizer19->Add( sbSizer10, 0, wxALL|wxEXPAND, 3 );


	bSizer30->Add( bSizer19, 1, wxEXPAND, 5 );


	pMainSplitterRightPanel_->SetSizer( bSizer30 );
	pMainSplitterRightPanel_->Layout();
	bSizer30->Fit( pMainSplitterRightPanel_ );
	pMainSplitter_->SplitVertically( pMainSplitterLeftPanel_, pMainSplitterRightPanel_, 250 );
	bSizer28->Add( pMainSplitter_, 1, wxEXPAND, 3 );


	pMainFrameBoxSizer_->Add( bSizer28, 1, wxEXPAND, 5 );


	this->SetSizer( pMainFrameBoxSizer_ );
	this->Layout();
	pMainStatusBar_ = this->CreateStatusBar( 1, wxSTB_SIZEGRIP, ID_MAINSTATUSBAR );

	this->Centre( wxBOTH );
}

Regard3DMainFrameBase::~Regard3DMainFrameBase()
{
}

BEGIN_EVENT_TABLE( NewProjectDialogBase, wxDialog )
	EVT_RADIOBUTTON( ID_USEDEFAULTPROJECTPATHRADIOBUTTON, NewProjectDialogBase::_wxFB_OnUseDefaultProjectPathRadioButton )
	EVT_RADIOBUTTON( ID_SETPROJECTPATHRADIOBUTTON, NewProjectDialogBase::_wxFB_OnSetProjectPathRadioButton )
	EVT_DIRPICKER_CHANGED( ID_PROJECTPATHDIRPICKER, NewProjectDialogBase::_wxFB_OnProjectPathChanged )
	EVT_TEXT( ID_PROJECTNAMETEXTCTRL, NewProjectDialogBase::_wxFB_OnProjectNameText )
	EVT_BUTTON( wxID_OK, NewProjectDialogBase::_wxFB_OnOK )
END_EVENT_TABLE()

NewProjectDialogBase::NewProjectDialogBase( wxWindow* parent, wxWindowID id, const wxString& title, const wxPoint& pos, const wxSize& size, long style ) : wxDialog( parent, id, title, pos, size, style )
{
	this->SetSizeHints( wxSize( 550,270 ), wxDefaultSize );

	wxBoxSizer* bSizer13;
	bSizer13 = new wxBoxSizer( wxVERTICAL );

	m_panel7 = new wxPanel( this, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer14;
	bSizer14 = new wxBoxSizer( wxVERTICAL );

	wxStaticBoxSizer* sbSizer7;
	sbSizer7 = new wxStaticBoxSizer( new wxStaticBox( m_panel7, wxID_ANY, wxT("Project path") ), wxVERTICAL );

	pUseDefaultProjectPathRadioButton_ = new wxRadioButton( sbSizer7->GetStaticBox(), ID_USEDEFAULTPROJECTPATHRADIOBUTTON, wxT("Use default project path"), wxDefaultPosition, wxDefaultSize, 0 );
	pUseDefaultProjectPathRadioButton_->SetValue( true );
	sbSizer7->Add( pUseDefaultProjectPathRadioButton_, 0, wxALL, 3 );

	pSetProjectPathRadioButton_ = new wxRadioButton( sbSizer7->GetStaticBox(), ID_SETPROJECTPATHRADIOBUTTON, wxT("Set project path:"), wxDefaultPosition, wxDefaultSize, 0 );
	sbSizer7->Add( pSetProjectPathRadioButton_, 0, wxALL, 3 );

	pProjectPathDirPicker_ = new wxDirPickerCtrl( sbSizer7->GetStaticBox(), ID_PROJECTPATHDIRPICKER, wxEmptyString, wxT("Select a folder"), wxDefaultPosition, wxDefaultSize, wxDIRP_DEFAULT_STYLE );
	pProjectPathDirPicker_->SetMinSize( wxSize( 500,25 ) );

	sbSizer7->Add( pProjectPathDirPicker_, 1, wxALL|wxEXPAND, 5 );


	bSizer14->Add( sbSizer7, 0, wxALL|wxEXPAND, 3 );

	wxStaticBoxSizer* sbSizer8;
	sbSizer8 = new wxStaticBoxSizer( new wxStaticBox( m_panel7, wxID_ANY, wxT("Project name") ), wxVERTICAL );

	wxFlexGridSizer* fgSizer2;
	fgSizer2 = new wxFlexGridSizer( 2, 2, 0, 0 );
	fgSizer2->AddGrowableCol( 1 );
	fgSizer2->SetFlexibleDirection( wxBOTH );
	fgSizer2->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticText6 = new wxStaticText( sbSizer8->GetStaticBox(), wxID_ANY, wxT("Project name:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText6->Wrap( -1 );
	fgSizer2->Add( m_staticText6, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pProjectNameTextCtrl_ = new wxTextCtrl( sbSizer8->GetStaticBox(), ID_PROJECTNAMETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, 0 );
	pProjectNameTextCtrl_->SetValidator( wxTextValidator( wxFILTER_NONE, &projectName_ ) );

	fgSizer2->Add( pProjectNameTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText7 = new wxStaticText( sbSizer8->GetStaticBox(), wxID_ANY, wxT("Project file:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText7->Wrap( -1 );
	fgSizer2->Add( m_staticText7, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pProjectFilenameTextCtrl_ = new wxTextCtrl( sbSizer8->GetStaticBox(), ID_PROJECTFILENAMETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer2->Add( pProjectFilenameTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );


	sbSizer8->Add( fgSizer2, 1, wxEXPAND, 5 );


	bSizer14->Add( sbSizer8, 0, wxALL|wxEXPAND, 3 );


	bSizer14->Add( 0, 0, 1, wxEXPAND, 5 );

	m_sdbSizer1 = new wxStdDialogButtonSizer();
	m_sdbSizer1OK = new wxButton( m_panel7, wxID_OK );
	m_sdbSizer1->AddButton( m_sdbSizer1OK );
	m_sdbSizer1Cancel = new wxButton( m_panel7, wxID_CANCEL );
	m_sdbSizer1->AddButton( m_sdbSizer1Cancel );
	m_sdbSizer1->Realize();

	bSizer14->Add( m_sdbSizer1, 0, wxALL|wxEXPAND, 3 );


	m_panel7->SetSizer( bSizer14 );
	m_panel7->Layout();
	bSizer14->Fit( m_panel7 );
	bSizer13->Add( m_panel7, 1, wxEXPAND, 0 );


	this->SetSizer( bSizer13 );
	this->Layout();
	bSizer13->Fit( this );

	this->Centre( wxBOTH );
}

NewProjectDialogBase::~NewProjectDialogBase()
{
}

BEGIN_EVENT_TABLE( Regard3DConsoleOutputFrameBase, wxFrame )
	EVT_CLOSE( Regard3DConsoleOutputFrameBase::_wxFB_OnConsoleOutputClose )
	EVT_BUTTON( ID_CLEARCONSOLEOUTPUTBUTTON, Regard3DConsoleOutputFrameBase::_wxFB_OnClearConsoleOutputButton )
END_EVENT_TABLE()

Regard3DConsoleOutputFrameBase::Regard3DConsoleOutputFrameBase( wxWindow* parent, wxWindowID id, const wxString& title, const wxPoint& pos, const wxSize& size, long style ) : wxFrame( parent, id, title, pos, size, style )
{
	this->SetSizeHints( wxDefaultSize, wxDefaultSize );

	wxBoxSizer* bSizer14;
	bSizer14 = new wxBoxSizer( wxVERTICAL );

	m_panel7 = new wxPanel( this, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer54;
	bSizer54 = new wxBoxSizer( wxVERTICAL );

	pConsoleOutputTextCtrl_ = new wxTextCtrl( m_panel7, ID_CONSOLEOUTPUTTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxHSCROLL|wxTE_MULTILINE|wxTE_READONLY );
	pConsoleOutputTextCtrl_->SetFont( wxFont( wxNORMAL_FONT->GetPointSize(), wxFONTFAMILY_TELETYPE, wxFONTSTYLE_NORMAL, wxFONTWEIGHT_NORMAL, false, wxEmptyString ) );

	bSizer54->Add( pConsoleOutputTextCtrl_, 1, wxALL|wxEXPAND, 3 );

	wxBoxSizer* bSizer15;
	bSizer15 = new wxBoxSizer( wxHORIZONTAL );


	bSizer15->Add( 0, 0, 1, wxEXPAND, 5 );

	pClearConsoleOutputButton_ = new wxButton( m_panel7, ID_CLEARCONSOLEOUTPUTBUTTON, wxT("Clear"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer15->Add( pClearConsoleOutputButton_, 0, wxALL, 3 );


	bSizer54->Add( bSizer15, 0, wxEXPAND, 5 );


	m_panel7->SetSizer( bSizer54 );
	m_panel7->Layout();
	bSizer54->Fit( m_panel7 );
	bSizer14->Add( m_panel7, 1, wxEXPAND, 5 );


	this->SetSizer( bSizer14 );
	this->Layout();

	this->Centre( wxBOTH );
}

Regard3DConsoleOutputFrameBase::~Regard3DConsoleOutputFrameBase()
{
}

BEGIN_EVENT_TABLE( Regard3DProgressDialogBase, wxDialog )
	EVT_BUTTON( ID_SHOWOUTPUTWINDOWBUTTON, Regard3DProgressDialogBase::_wxFB_OnShowOutputWindowButton )
	EVT_BUTTON( ID_ABORTBUTTON, Regard3DProgressDialogBase::_wxFB_OnAbortButton )
END_EVENT_TABLE()

Regard3DProgressDialogBase::Regard3DProgressDialogBase( wxWindow* parent, wxWindowID id, const wxString& title, const wxPoint& pos, const wxSize& size, long style ) : wxDialog( parent, id, title, pos, size, style )
{
	this->SetSizeHints( wxSize( 400,-1 ), wxDefaultSize );

	wxBoxSizer* bSizer16;
	bSizer16 = new wxBoxSizer( wxVERTICAL );

	m_panel8 = new wxPanel( this, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer17;
	bSizer17 = new wxBoxSizer( wxVERTICAL );

	wxFlexGridSizer* fgSizer3;
	fgSizer3 = new wxFlexGridSizer( 2, 2, 0, 0 );
	fgSizer3->AddGrowableCol( 1 );
	fgSizer3->SetFlexibleDirection( wxBOTH );
	fgSizer3->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	pProgressText_ = new wxStaticText( m_panel8, ID_PROGRESSTEXT, wxT("Status:"), wxDefaultPosition, wxDefaultSize, 0 );
	pProgressText_->Wrap( -1 );
	fgSizer3->Add( pProgressText_, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pProgressStatusTextCtrl_ = new wxTextCtrl( m_panel8, ID_PROGRESSSTATUSTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer3->Add( pProgressStatusTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText9 = new wxStaticText( m_panel8, wxID_ANY, wxT("Elapsed time:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText9->Wrap( -1 );
	fgSizer3->Add( m_staticText9, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pElapsedTimeTextCtrl_ = new wxTextCtrl( m_panel8, ID_ELAPSEDTIMETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer3->Add( pElapsedTimeTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );


	bSizer17->Add( fgSizer3, 0, wxALL|wxEXPAND, 12 );

	pProgressGauge_ = new wxGauge( m_panel8, ID_PROGRESSGAUGE, 100, wxDefaultPosition, wxSize( -1,15 ), wxGA_HORIZONTAL|wxGA_SMOOTH );
	bSizer17->Add( pProgressGauge_, 0, wxALL|wxEXPAND, 12 );

	wxBoxSizer* bSizer18;
	bSizer18 = new wxBoxSizer( wxHORIZONTAL );

	pShowOutputWindowButton_ = new wxButton( m_panel8, ID_SHOWOUTPUTWINDOWBUTTON, wxT("Show output window"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer18->Add( pShowOutputWindowButton_, 0, wxALL, 12 );

	pAbortButton_ = new wxButton( m_panel8, ID_ABORTBUTTON, wxT("Abort"), wxDefaultPosition, wxDefaultSize, 0 );
	pAbortButton_->Enable( false );
	pAbortButton_->SetToolTip( wxT("Stop the external program that is running this step.\nThe step is discarded, everything computed before it is kept.") );

	bSizer18->Add( pAbortButton_, 0, wxALL, 12 );


	bSizer17->Add( bSizer18, 0, wxEXPAND, 5 );


	m_panel8->SetSizer( bSizer17 );
	m_panel8->Layout();
	bSizer17->Fit( m_panel8 );
	bSizer16->Add( m_panel8, 1, wxEXPAND, 0 );


	this->SetSizer( bSizer16 );
	this->Layout();

	this->Centre( wxBOTH );
}

Regard3DProgressDialogBase::~Regard3DProgressDialogBase()
{
}

BEGIN_EVENT_TABLE( Regard3DImagePreviewDialogBase, wxDialog )
	EVT_CLOSE( Regard3DImagePreviewDialogBase::_wxFB_OnClose )
	EVT_INIT_DIALOG( Regard3DImagePreviewDialogBase::_wxFB_OnInitDialog )
	EVT_CHOICE( ID_KEYPOINTTYPECHOICE, Regard3DImagePreviewDialogBase::_wxFB_OnKeypointTypeChoice )
	EVT_CHECKBOX( ID_SHOWSINGLEKEYPOINTSCHECKBOX, Regard3DImagePreviewDialogBase::_wxFB_OnShowSingleKeypointsCheckBox )
	EVT_CHOICE( ID_MATCHESCHOICE, Regard3DImagePreviewDialogBase::_wxFB_OnMatchesChoice )
	EVT_CHECKBOX( ID_ENABLETRACKFILTERCHECKBOX, Regard3DImagePreviewDialogBase::_wxFB_OnEnableTrackFilter )
	EVT_BUTTON( ID_ZOOMINBUTTON, Regard3DImagePreviewDialogBase::_wxFB_OnZoomInButton )
	EVT_BUTTON( ID_ZOOMOUTBUTTON, Regard3DImagePreviewDialogBase::_wxFB_OnZoomOutButton )
	EVT_BUTTON( ID_CLOSEBUTTON, Regard3DImagePreviewDialogBase::_wxFB_OnCloseButton )
END_EVENT_TABLE()

Regard3DImagePreviewDialogBase::Regard3DImagePreviewDialogBase( wxWindow* parent, wxWindowID id, const wxString& title, const wxPoint& pos, const wxSize& size, long style ) : wxDialog( parent, id, title, pos, size, style )
{
	this->SetSizeHints( wxSize( 400,200 ), wxDefaultSize );

	wxBoxSizer* bSizer21;
	bSizer21 = new wxBoxSizer( wxVERTICAL );

	pImagePreviewDialogPanel_ = new wxPanel( this, ID_IMAGEPREVIEWDIALOGPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer22;
	bSizer22 = new wxBoxSizer( wxVERTICAL );

	pImagePanel_ = new ImagePanel(pImagePreviewDialogPanel_);
	bSizer22->Add( pImagePanel_, 1, wxALL|wxEXPAND, 3 );

	wxBoxSizer* bSizer23;
	bSizer23 = new wxBoxSizer( wxHORIZONTAL );

	wxArrayString pKeypointTypeChoice_Choices;
	pKeypointTypeChoice_ = new wxChoice( pImagePreviewDialogPanel_, ID_KEYPOINTTYPECHOICE, wxDefaultPosition, wxDefaultSize, pKeypointTypeChoice_Choices, 0 );
	pKeypointTypeChoice_->SetSelection( 0 );
	bSizer23->Add( pKeypointTypeChoice_, 0, wxALL, 3 );

	pShowSingleKeypointsCheckBox_ = new wxCheckBox( pImagePreviewDialogPanel_, ID_SHOWSINGLEKEYPOINTSCHECKBOX, wxT("Show Single Keypoints"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer23->Add( pShowSingleKeypointsCheckBox_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	wxArrayString pMatchesChoice_Choices;
	pMatchesChoice_ = new wxChoice( pImagePreviewDialogPanel_, ID_MATCHESCHOICE, wxDefaultPosition, wxDefaultSize, pMatchesChoice_Choices, 0 );
	pMatchesChoice_->SetSelection( 0 );
	bSizer23->Add( pMatchesChoice_, 0, wxALL, 3 );

	pEnableTrackFilterCheckBox_ = new wxCheckBox( pImagePreviewDialogPanel_, ID_ENABLETRACKFILTERCHECKBOX, wxT("Enable Track Filter"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer23->Add( pEnableTrackFilterCheckBox_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	bSizer23->Add( 0, 0, 1, wxEXPAND, 5 );

	m_staticText10 = new wxStaticText( pImagePreviewDialogPanel_, wxID_ANY, wxT("Zoom:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText10->Wrap( -1 );
	bSizer23->Add( m_staticText10, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pZoomFactorTextCtrl_ = new wxTextCtrl( pImagePreviewDialogPanel_, ID_ZOOMFACTORTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	bSizer23->Add( pZoomFactorTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pZoomInButton_ = new wxButton( pImagePreviewDialogPanel_, ID_ZOOMINBUTTON, wxT("Zoom in"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer23->Add( pZoomInButton_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pZoomOutButton_ = new wxButton( pImagePreviewDialogPanel_, ID_ZOOMOUTBUTTON, wxT("Zoom out"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer23->Add( pZoomOutButton_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	bSizer23->Add( 0, 0, 1, wxEXPAND, 5 );

	pCloseButton_ = new wxButton( pImagePreviewDialogPanel_, ID_CLOSEBUTTON, wxT("Close"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer23->Add( pCloseButton_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	bSizer22->Add( bSizer23, 0, wxEXPAND, 5 );


	pImagePreviewDialogPanel_->SetSizer( bSizer22 );
	pImagePreviewDialogPanel_->Layout();
	bSizer22->Fit( pImagePreviewDialogPanel_ );
	bSizer21->Add( pImagePreviewDialogPanel_, 1, wxEXPAND, 0 );


	this->SetSizer( bSizer21 );
	this->Layout();

	this->Centre( wxBOTH );
}

Regard3DImagePreviewDialogBase::~Regard3DImagePreviewDialogBase()
{
}

BEGIN_EVENT_TABLE( Regard3DPictureSetDialogBase, wxDialog )
	EVT_INIT_DIALOG( Regard3DPictureSetDialogBase::_wxFB_OnInitDialog )
	EVT_BUTTON( ID_ADDFILESBUTTON, Regard3DPictureSetDialogBase::_wxFB_OnAddFilesButton )
	EVT_BUTTON( ID_REMOVESELECTEDFILESBUTTON, Regard3DPictureSetDialogBase::_wxFB_OnRemoveSelectedFilesButton )
	EVT_BUTTON( ID_CLEARFILELISTBUTTON, Regard3DPictureSetDialogBase::_wxFB_OnClearFileListButton )
	EVT_LIST_COL_CLICK( ID_IMAGELISTCTRL, Regard3DPictureSetDialogBase::_wxFB_OnImageListColClick )
	EVT_LIST_ITEM_DESELECTED( ID_IMAGELISTCTRL, Regard3DPictureSetDialogBase::_wxFB_OnImageListItemDeselected )
	EVT_LIST_ITEM_RIGHT_CLICK( ID_IMAGELISTCTRL, Regard3DPictureSetDialogBase::_wxFB_OnListItemRightClick )
	EVT_LIST_ITEM_SELECTED( ID_IMAGELISTCTRL, Regard3DPictureSetDialogBase::_wxFB_OnImageListItemSelected )
	EVT_LIST_KEY_DOWN( ID_IMAGELISTCTRL, Regard3DPictureSetDialogBase::_wxFB_OnImageListKeyDown )
	EVT_BUTTON( wxID_CANCEL, Regard3DPictureSetDialogBase::_wxFB_OnCancel )
	EVT_BUTTON( wxID_OK, Regard3DPictureSetDialogBase::_wxFB_OnOK )
END_EVENT_TABLE()

Regard3DPictureSetDialogBase::Regard3DPictureSetDialogBase( wxWindow* parent, wxWindowID id, const wxString& title, const wxPoint& pos, const wxSize& size, long style ) : wxDialog( parent, id, title, pos, size, style )
{
	this->SetSizeHints( wxSize( 500,300 ), wxDefaultSize );

	wxBoxSizer* bSizer25;
	bSizer25 = new wxBoxSizer( wxVERTICAL );

	m_panel13 = new wxPanel( this, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer26;
	bSizer26 = new wxBoxSizer( wxVERTICAL );

	pCentralSplitter_ = new wxSplitterWindow( m_panel13, ID_PCENTRALSPLITTER_, wxDefaultPosition, wxDefaultSize, wxSP_3D );
	pCentralSplitter_->Connect( wxEVT_IDLE, wxIdleEventHandler( Regard3DPictureSetDialogBase::pCentralSplitter_OnIdle ), NULL, this );

	m_panel10 = new wxPanel( pCentralSplitter_, wxID_ANY, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxStaticBoxSizer* sbSizer12;
	sbSizer12 = new wxStaticBoxSizer( new wxStaticBox( m_panel10, wxID_ANY, wxT("Image list") ), wxVERTICAL );

	wxBoxSizer* bSizer7;
	bSizer7 = new wxBoxSizer( wxHORIZONTAL );

	pAddFilesButton_ = new wxButton( sbSizer12->GetStaticBox(), ID_ADDFILESBUTTON, wxT("Add files..."), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer7->Add( pAddFilesButton_, 0, wxALL, 3 );

	pRemoveSelectedFilesButton_ = new wxButton( sbSizer12->GetStaticBox(), ID_REMOVESELECTEDFILESBUTTON, wxT("Remove selected files"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer7->Add( pRemoveSelectedFilesButton_, 0, wxALL, 3 );

	pClearFileListButton_ = new wxButton( sbSizer12->GetStaticBox(), ID_CLEARFILELISTBUTTON, wxT("Clear file list"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer7->Add( pClearFileListButton_, 0, wxALL, 3 );


	sbSizer12->Add( bSizer7, 0, wxEXPAND, 5 );

	pImageListCtrl_ = new wxListCtrl( sbSizer12->GetStaticBox(), ID_IMAGELISTCTRL, wxDefaultPosition, wxDefaultSize, wxLC_NO_SORT_HEADER|wxLC_REPORT );
	pImageListCtrl_->SetMinSize( wxSize( 600,500 ) );

	sbSizer12->Add( pImageListCtrl_, 1, wxALL|wxEXPAND, 3 );

	wxStaticBoxSizer* sbSizer14;
	sbSizer14 = new wxStaticBoxSizer( new wxStaticBox( sbSizer12->GetStaticBox(), wxID_ANY, wxT("Picture set") ), wxVERTICAL );

	wxFlexGridSizer* fgSizer5;
	fgSizer5 = new wxFlexGridSizer( 1, 2, 0, 0 );
	fgSizer5->AddGrowableCol( 1 );
	fgSizer5->SetFlexibleDirection( wxBOTH );
	fgSizer5->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticText14 = new wxStaticText( sbSizer14->GetStaticBox(), wxID_ANY, wxT("Picture set name:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText14->Wrap( -1 );
	fgSizer5->Add( m_staticText14, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pPictureSetNameTextCtrl_ = new wxTextCtrl( sbSizer14->GetStaticBox(), ID_PICTURESETNAMETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, 0 );
	fgSizer5->Add( pPictureSetNameTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );


	sbSizer14->Add( fgSizer5, 1, wxEXPAND, 3 );


	sbSizer12->Add( sbSizer14, 0, wxALL|wxEXPAND, 3 );


	m_panel10->SetSizer( sbSizer12 );
	m_panel10->Layout();
	sbSizer12->Fit( m_panel10 );
	pImagePreviewPanel_ = new wxPanel( pCentralSplitter_, ID_IMAGEPREVIEWPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxStaticBoxSizer* sbSizer13;
	sbSizer13 = new wxStaticBoxSizer( new wxStaticBox( pImagePreviewPanel_, wxID_ANY, wxT("Preview") ), wxVERTICAL );

	pPreviewCanvas_ = new PreviewCanvas(pImagePreviewPanel_);
	pPreviewCanvas_->SetMinSize( wxSize( 600,600 ) );

	sbSizer13->Add( pPreviewCanvas_, 1, wxALL|wxEXPAND, 3 );


	pImagePreviewPanel_->SetSizer( sbSizer13 );
	pImagePreviewPanel_->Layout();
	sbSizer13->Fit( pImagePreviewPanel_ );
	pCentralSplitter_->SplitVertically( m_panel10, pImagePreviewPanel_, 0 );
	bSizer26->Add( pCentralSplitter_, 1, wxALL|wxEXPAND, 3 );

	m_sdbSizer2 = new wxStdDialogButtonSizer();
	m_sdbSizer2OK = new wxButton( m_panel13, wxID_OK );
	m_sdbSizer2->AddButton( m_sdbSizer2OK );
	m_sdbSizer2Cancel = new wxButton( m_panel13, wxID_CANCEL );
	m_sdbSizer2->AddButton( m_sdbSizer2Cancel );
	m_sdbSizer2->Realize();

	bSizer26->Add( m_sdbSizer2, 0, wxALL|wxEXPAND, 3 );


	m_panel13->SetSizer( bSizer26 );
	m_panel13->Layout();
	bSizer26->Fit( m_panel13 );
	bSizer25->Add( m_panel13, 1, wxEXPAND, 5 );


	this->SetSizer( bSizer25 );
	this->Layout();
	bSizer25->Fit( this );

	this->Centre( wxBOTH );
}

Regard3DPictureSetDialogBase::~Regard3DPictureSetDialogBase()
{
}

BEGIN_EVENT_TABLE( Regard3DComputeMatchesDialogBase, wxDialog )
	EVT_CLOSE( Regard3DComputeMatchesDialogBase::_wxFB_OnClose )
	EVT_INIT_DIALOG( Regard3DComputeMatchesDialogBase::_wxFB_OnInitDialog )
	EVT_COMMAND_SCROLL( ID_KEYPOINTSENSITIVITYSLIDER, Regard3DComputeMatchesDialogBase::_wxFB_OnKeypointSensitivitySlider )
	EVT_COMMAND_SCROLL( ID_KEYPOINTMATCHINGRATIOSLIDER, Regard3DComputeMatchesDialogBase::_wxFB_OnKeypointMatchingRatioSlider )
	EVT_BUTTON( wxID_OK, Regard3DComputeMatchesDialogBase::_wxFB_OnOKButtonClick )
END_EVENT_TABLE()

Regard3DComputeMatchesDialogBase::Regard3DComputeMatchesDialogBase( wxWindow* parent, wxWindowID id, const wxString& title, const wxPoint& pos, const wxSize& size, long style ) : wxDialog( parent, id, title, pos, size, style )
{
	this->SetSizeHints( wxSize( 680,230 ), wxDefaultSize );

	wxBoxSizer* bSizer35;
	bSizer35 = new wxBoxSizer( wxVERTICAL );

	pComputeMatchesDialogPanel_ = new wxPanel( this, ID_COMPUTEMATCHESDIALOGPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer36;
	bSizer36 = new wxBoxSizer( wxVERTICAL );

	pMatchingEngineChoicebook_ = new wxChoicebook( pComputeMatchesDialogPanel_, ID_MATCHINGENGINECHOICEBOOK, wxDefaultPosition, wxDefaultSize, wxCHB_DEFAULT );
	pR3DMatchingPanel_ = new wxPanel( pMatchingEngineChoicebook_, ID_R3DMATCHINGPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizerR3DMatching;
	bSizerR3DMatching = new wxBoxSizer( wxVERTICAL );

	wxStaticBoxSizer* sbSizer3;
	sbSizer3 = new wxStaticBoxSizer( new wxStaticBox( pR3DMatchingPanel_, wxID_ANY, wxT("Image correlations parameters") ), wxVERTICAL );

	wxFlexGridSizer* fgSizer1;
	fgSizer1 = new wxFlexGridSizer( 2, 4, 0, 0 );
	fgSizer1->AddGrowableCol( 2 );
	fgSizer1->SetFlexibleDirection( wxHORIZONTAL );
	fgSizer1->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticText1 = new wxStaticText( sbSizer3->GetStaticBox(), wxID_ANY, wxT("Keypoint sensitivity:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText1->Wrap( -1 );
	fgSizer1->Add( m_staticText1, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pKeypointSensitivityTextCtrl_ = new wxTextCtrl( sbSizer3->GetStaticBox(), ID_KEYPOINTSENSITIVITYTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pKeypointSensitivityTextCtrl_->SetMinSize( wxSize( 120,-1 ) );

	fgSizer1->Add( pKeypointSensitivityTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pKeypointSensitivitySlider_ = new wxSlider( sbSizer3->GetStaticBox(), ID_KEYPOINTSENSITIVITYSLIDER, 1, 0, 3, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_BOTH|wxSL_HORIZONTAL );
	pKeypointSensitivitySlider_->SetToolTip( wxT("This parameter defines how many keypoints are generated. Lower value means higher sensitivity and thus more keypoints.") );
	pKeypointSensitivitySlider_->SetMinSize( wxSize( 200,-1 ) );

	fgSizer1->Add( pKeypointSensitivitySlider_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	pKeypointSensitivityValTextCtrl_ = new wxTextCtrl( sbSizer3->GetStaticBox(), ID_KEYPOINTSENSITIVITYVALTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer1->Add( pKeypointSensitivityValTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	m_staticText2 = new wxStaticText( sbSizer3->GetStaticBox(), wxID_ANY, wxT("Keypoint matching ratio:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText2->Wrap( -1 );
	fgSizer1->Add( m_staticText2, 0, wxALIGN_CENTER_VERTICAL|wxALL, 5 );

	pKeypointMatchingRatioTextCtrl_ = new wxTextCtrl( sbSizer3->GetStaticBox(), ID_KEYPOINTMATCHINGRATIOTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	pKeypointMatchingRatioTextCtrl_->SetMinSize( wxSize( 120,-1 ) );

	fgSizer1->Add( pKeypointMatchingRatioTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pKeypointMatchingRatioSlider_ = new wxSlider( sbSizer3->GetStaticBox(), ID_KEYPOINTMATCHINGRATIOSLIDER, 1, 0, 3, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_BOTH|wxSL_HORIZONTAL );
	pKeypointMatchingRatioSlider_->SetToolTip( wxT("Nearest Neighbor distance ratio. This parameter defines how similar two keypoints must be in relation to the next best keypoint in order to be accepted.") );
	pKeypointMatchingRatioSlider_->SetMinSize( wxSize( 200,-1 ) );

	fgSizer1->Add( pKeypointMatchingRatioSlider_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	pKeypointMatchingRatioValTextCtrl_ = new wxTextCtrl( sbSizer3->GetStaticBox(), ID_KEYPOINTMATCHINGRATIOVALTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer1->Add( pKeypointMatchingRatioValTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	sbSizer3->Add( fgSizer1, 0, wxEXPAND, 3 );

	wxBoxSizer* bSizer57;
	bSizer57 = new wxBoxSizer( wxHORIZONTAL );

	wxString pKeypointDetectorRadioBox_Choices[] = { wxT("Classic A-KAZE"), wxT("Fast A-KAZE") };
	int pKeypointDetectorRadioBox_NChoices = sizeof( pKeypointDetectorRadioBox_Choices ) / sizeof( wxString );
	pKeypointDetectorRadioBox_ = new wxRadioBox( sbSizer3->GetStaticBox(), ID_KEYPOINTDETECTORRADIOBOX, wxT("Keypoint detector"), wxDefaultPosition, wxDefaultSize, pKeypointDetectorRadioBox_NChoices, pKeypointDetectorRadioBox_Choices, 1, wxRA_SPECIFY_COLS );
	pKeypointDetectorRadioBox_->SetSelection( 0 );
	bSizer57->Add( pKeypointDetectorRadioBox_, 0, wxALL, 3 );

	pAddTBMRDetectorCheckBox_ = new wxCheckBox( sbSizer3->GetStaticBox(), ID_ADDTBMRDETECTORCHECKBOX, wxT("Add TBMR"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer57->Add( pAddTBMRDetectorCheckBox_, 0, wxALL, 3 );

	wxStaticBoxSizer* sbSizer221;
	sbSizer221 = new wxStaticBoxSizer( new wxStaticBox( sbSizer3->GetStaticBox(), wxID_ANY, wxT("Matching algorithm") ), wxVERTICAL );

	wxString pMatchingAlgorithmChoice_Choices[] = { wxT("FLANN"), wxT("Brute Force"), wxT("MRPT"), wxT("HNSW - Fast"), wxT("HNSW - Medium"), wxT("HNSW - Precise") };
	int pMatchingAlgorithmChoice_NChoices = sizeof( pMatchingAlgorithmChoice_Choices ) / sizeof( wxString );
	pMatchingAlgorithmChoice_ = new wxChoice( sbSizer221->GetStaticBox(), ID_MATCHINGALGORITHMCHOICE, wxDefaultPosition, wxDefaultSize, pMatchingAlgorithmChoice_NChoices, pMatchingAlgorithmChoice_Choices, 0 );
	pMatchingAlgorithmChoice_->SetSelection( 0 );
	sbSizer221->Add( pMatchingAlgorithmChoice_, 0, wxALL, 3 );


	bSizer57->Add( sbSizer221, 0, wxALL|wxEXPAND, 3 );


	sbSizer3->Add( bSizer57, 0, wxEXPAND, 5 );


	bSizerR3DMatching->Add( sbSizer3, 1, wxALL|wxEXPAND, 3 );


	pR3DMatchingPanel_->SetSizer( bSizerR3DMatching );
	pR3DMatchingPanel_->Layout();
	bSizerR3DMatching->Fit( pR3DMatchingPanel_ );
	pMatchingEngineChoicebook_->AddPage( pR3DMatchingPanel_, wxT("Regard3D (built-in)"), true );
	pOpenMVGMatchingPanel_ = new wxPanel( pMatchingEngineChoicebook_, ID_OPENMVGMATCHINGPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizerOpenMVGMatching;
	bSizerOpenMVGMatching = new wxBoxSizer( wxVERTICAL );

	wxStaticBoxSizer* sbSizerOMVGFeatures;
	sbSizerOMVGFeatures = new wxStaticBoxSizer( new wxStaticBox( pOpenMVGMatchingPanel_, wxID_ANY, wxT("Features (openMVG_main_ComputeFeatures)") ), wxVERTICAL );

	wxFlexGridSizer* fgSizerOMVGFeatures;
	fgSizerOMVGFeatures = new wxFlexGridSizer( 4, 2, 0, 0 );
	fgSizerOMVGFeatures->AddGrowableCol( 1 );
	fgSizerOMVGFeatures->SetFlexibleDirection( wxHORIZONTAL );
	fgSizerOMVGFeatures->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticTextOMVG1 = new wxStaticText( sbSizerOMVGFeatures->GetStaticBox(), wxID_ANY, wxT("Describer method:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVG1->Wrap( -1 );
	fgSizerOMVGFeatures->Add( m_staticTextOMVG1, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	wxString pOMVGDescriberMethodChoice_Choices[] = { wxT("SIFT"), wxT("SIFT_ANATOMY"), wxT("AKAZE_FLOAT"), wxT("AKAZE_MLDB"), wxT("AKAZE_OPENCV"), wxT("SIFT_OPENCV") };
	int pOMVGDescriberMethodChoice_NChoices = sizeof( pOMVGDescriberMethodChoice_Choices ) / sizeof( wxString );
	pOMVGDescriberMethodChoice_ = new wxChoice( sbSizerOMVGFeatures->GetStaticBox(), ID_OMVGDESCRIBERMETHODCHOICE, wxDefaultPosition, wxDefaultSize, pOMVGDescriberMethodChoice_NChoices, pOMVGDescriberMethodChoice_Choices, 0 );
	pOMVGDescriberMethodChoice_->SetSelection( 0 );
	pOMVGDescriberMethodChoice_->SetToolTip( wxT("Which feature detector and descriptor is used. SIFT is the reference choice, AKAZE_FLOAT often spreads its features more evenly. AKAZE_MLDB produces binary descriptors and therefore needs a Hamming matcher. The two OPENCV entries need the separate openMVG_main_ComputeFeatures_OpenCV executable.") );

	fgSizerOMVGFeatures->Add( pOMVGDescriberMethodChoice_, 0, wxEXPAND | wxALL, 3 );

	m_staticTextOMVG2 = new wxStaticText( sbSizerOMVGFeatures->GetStaticBox(), wxID_ANY, wxT("Describer preset:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVG2->Wrap( -1 );
	fgSizerOMVGFeatures->Add( m_staticTextOMVG2, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	wxString pOMVGDescriberPresetChoice_Choices[] = { wxT("NORMAL"), wxT("HIGH"), wxT("ULTRA") };
	int pOMVGDescriberPresetChoice_NChoices = sizeof( pOMVGDescriberPresetChoice_Choices ) / sizeof( wxString );
	pOMVGDescriberPresetChoice_ = new wxChoice( sbSizerOMVGFeatures->GetStaticBox(), ID_OMVGDESCRIBERPRESETCHOICE, wxDefaultPosition, wxDefaultSize, pOMVGDescriberPresetChoice_NChoices, pOMVGDescriberPresetChoice_Choices, 0 );
	pOMVGDescriberPresetChoice_->SetSelection( 0 );
	pOMVGDescriberPresetChoice_->SetToolTip( wxT("How many features to extract per image. HIGH and ULTRA lower the detection threshold and give more features, at the cost of time and memory. Start with NORMAL and raise it if too few images are reconstructed.") );

	fgSizerOMVGFeatures->Add( pOMVGDescriberPresetChoice_, 0, wxEXPAND | wxALL, 3 );

	m_staticTextOMVG3 = new wxStaticText( sbSizerOMVGFeatures->GetStaticBox(), wxID_ANY, wxT("Threads (0 = all cores):"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVG3->Wrap( -1 );
	fgSizerOMVGFeatures->Add( m_staticTextOMVG3, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	pOMVGNumThreadsTextCtrl_ = new wxTextCtrl( sbSizerOMVGFeatures->GetStaticBox(), ID_OMVGNUMTHREADSTEXTCTRL, wxT("0"), wxDefaultPosition, wxDefaultSize, 0 );
	pOMVGNumThreadsTextCtrl_->SetToolTip( wxT("How many images are described in parallel. 0 lets OpenMVG use all cores.") );

	fgSizerOMVGFeatures->Add( pOMVGNumThreadsTextCtrl_, 0, wxEXPAND | wxALL, 3 );

	pOMVGLocalContrastCheckBox_ = new wxCheckBox( sbSizerOMVGFeatures->GetStaticBox(), ID_OMVGLOCALCONTRASTCHECKBOX, wxT("Boost local contrast"), wxDefaultPosition, wxDefaultSize, 0 );
	pOMVGLocalContrastCheckBox_->SetToolTip( wxT("Evens out the local contrast before the features are detected (Wallis filter). Finds many more features on smooth surfaces with little texture, but also amplifies image noise, and matching takes longer. Works best with the HIGH preset. Only available for SIFT.") );

	fgSizerOMVGFeatures->Add( pOMVGLocalContrastCheckBox_, 0, wxEXPAND | wxALL, 3 );

	pOMVGUprightCheckBox_ = new wxCheckBox( sbSizerOMVGFeatures->GetStaticBox(), ID_OMVGUPRIGHTCHECKBOX, wxT("Upright features"), wxDefaultPosition, wxDefaultSize, 0 );
	pOMVGUprightCheckBox_->SetToolTip( wxT("Fix the feature orientation to \"up\" instead of estimating it per feature. Only for image sets that share the same up direction. There it is faster and the descriptors are more distinctive, but rotated images will no longer match.") );

	fgSizerOMVGFeatures->Add( pOMVGUprightCheckBox_, 0, wxEXPAND | wxALL, 3 );


	sbSizerOMVGFeatures->Add( fgSizerOMVGFeatures, 1, wxEXPAND | wxALL, 3 );


	bSizerOpenMVGMatching->Add( sbSizerOMVGFeatures, 0, wxEXPAND | wxALL, 3 );

	wxStaticBoxSizer* sbSizerOMVGPairs;
	sbSizerOMVGPairs = new wxStaticBoxSizer( new wxStaticBox( pOpenMVGMatchingPanel_, wxID_ANY, wxT("Pair generation (openMVG_main_PairGenerator / ComputeVLAD)") ), wxVERTICAL );

	wxFlexGridSizer* fgSizerOMVGPairs;
	fgSizerOMVGPairs = new wxFlexGridSizer( 6, 2, 0, 0 );
	fgSizerOMVGPairs->AddGrowableCol( 1 );
	fgSizerOMVGPairs->SetFlexibleDirection( wxHORIZONTAL );
	fgSizerOMVGPairs->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticTextOMVG5 = new wxStaticText( sbSizerOMVGPairs->GetStaticBox(), wxID_ANY, wxT("Pair mode:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVG5->Wrap( -1 );
	fgSizerOMVGPairs->Add( m_staticTextOMVG5, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	wxString pOMVGPairModeChoice_Choices[] = { wxT("Exhaustive"), wxT("Contiguous"), wxT("VLAD image retrieval") };
	int pOMVGPairModeChoice_NChoices = sizeof( pOMVGPairModeChoice_Choices ) / sizeof( wxString );
	pOMVGPairModeChoice_ = new wxChoice( sbSizerOMVGPairs->GetStaticBox(), ID_OMVGPAIRMODECHOICE, wxDefaultPosition, wxDefaultSize, pOMVGPairModeChoice_NChoices, pOMVGPairModeChoice_Choices, 0 );
	pOMVGPairModeChoice_->SetSelection( 0 );
	pOMVGPairModeChoice_->SetToolTip( wxT("Which image pairs are tried. Exhaustive tries every pair, the safe choice for an unordered set of photos. Contiguous only matches each image with the following ones, which is much faster for a video or a sequence that was shot in order. VLAD image retrieval matches each image only with the images that look most similar to it (openMVG_main_ComputeVLAD), which saves a lot of time on large unordered sets. VLAD needs SIFT, SIFT_ANATOMY or AKAZE_FLOAT features.") );

	fgSizerOMVGPairs->Add( pOMVGPairModeChoice_, 0, wxEXPAND | wxALL, 3 );

	m_staticTextOMVG6 = new wxStaticText( sbSizerOMVGPairs->GetStaticBox(), wxID_ANY, wxT("Contiguous count:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVG6->Wrap( -1 );
	fgSizerOMVGPairs->Add( m_staticTextOMVG6, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	pOMVGContiguousCountTextCtrl_ = new wxTextCtrl( sbSizerOMVGPairs->GetStaticBox(), ID_OMVGCONTIGUOUSCOUNTTEXTCTRL, wxT("5"), wxDefaultPosition, wxDefaultSize, 0 );
	pOMVGContiguousCountTextCtrl_->SetToolTip( wxT("How many following images each image is matched against, in contiguous mode. 5 matches image 0 with 1 to 5, image 1 with 2 to 6, and so on.") );

	fgSizerOMVGPairs->Add( pOMVGContiguousCountTextCtrl_, 0, wxEXPAND | wxALL, 3 );

	m_staticTextOMVGVlad1 = new wxStaticText( sbSizerOMVGPairs->GetStaticBox(), wxID_ANY, wxT("Neighbours per image (0 = 30%):"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVGVlad1->Wrap( -1 );
	fgSizerOMVGPairs->Add( m_staticTextOMVGVlad1, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	pOMVGVladNeighborsTextCtrl_ = new wxTextCtrl( sbSizerOMVGPairs->GetStaticBox(), ID_OMVGVLADNEIGHBORSTEXTCTRL, wxT("0"), wxDefaultPosition, wxDefaultSize, 0 );
	pOMVGVladNeighborsTextCtrl_->SetToolTip( wxT("VLAD image retrieval: how many of the most similar images each image is matched with. 0 uses 30% of the images, rounded up. Fewer neighbours is faster, but too few can leave parts of the scene unconnected.") );

	fgSizerOMVGPairs->Add( pOMVGVladNeighborsTextCtrl_, 0, wxEXPAND | wxALL, 3 );

	m_staticTextOMVGVlad2 = new wxStaticText( sbSizerOMVGPairs->GetStaticBox(), wxID_ANY, wxT("Codebook size:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVGVlad2->Wrap( -1 );
	fgSizerOMVGPairs->Add( m_staticTextOMVGVlad2, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	pOMVGVladCodebookSizeTextCtrl_ = new wxTextCtrl( sbSizerOMVGPairs->GetStaticBox(), ID_OMVGVLADCODEBOOKSIZETEXTCTRL, wxT("128"), wxDefaultPosition, wxDefaultSize, 0 );
	pOMVGVladCodebookSizeTextCtrl_->SetToolTip( wxT("VLAD image retrieval: number of visual words (k-means centroids) the image descriptors are built from. 128 is the OpenMVG default.") );

	fgSizerOMVGPairs->Add( pOMVGVladCodebookSizeTextCtrl_, 0, wxEXPAND | wxALL, 3 );

	m_staticTextOMVGVlad3 = new wxStaticText( sbSizerOMVGPairs->GetStaticBox(), wxID_ANY, wxT("Codebook features (0 = all):"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVGVlad3->Wrap( -1 );
	fgSizerOMVGPairs->Add( m_staticTextOMVGVlad3, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	pOMVGVladMaxFeaturesTextCtrl_ = new wxTextCtrl( sbSizerOMVGPairs->GetStaticBox(), ID_OMVGVLADMAXFEATURESTEXTCTRL, wxT("0"), wxDefaultPosition, wxDefaultSize, 0 );
	pOMVGVladMaxFeaturesTextCtrl_->SetToolTip( wxT("VLAD image retrieval: at most this many features, spread evenly over the images, are used to learn the codebook. 0 uses all of them; set a limit if learning takes too long on a large image set.") );

	fgSizerOMVGPairs->Add( pOMVGVladMaxFeaturesTextCtrl_, 0, wxEXPAND | wxALL, 3 );

	m_staticTextOMVGVlad4 = new wxStaticText( sbSizerOMVGPairs->GetStaticBox(), wxID_ANY, wxT("VLAD normalization:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVGVlad4->Wrap( -1 );
	fgSizerOMVGPairs->Add( m_staticTextOMVGVlad4, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	wxString pOMVGVladFlavorChoice_Choices[] = { wxT("Signed square root (Jegou 2012)"), wxT("Intra-normalization (Arandjelovic 2013)"), wxT("Residual normalization (Delhumeau 2013)") };
	int pOMVGVladFlavorChoice_NChoices = sizeof( pOMVGVladFlavorChoice_Choices ) / sizeof( wxString );
	pOMVGVladFlavorChoice_ = new wxChoice( sbSizerOMVGPairs->GetStaticBox(), ID_OMVGVLADFLAVORCHOICE, wxDefaultPosition, wxDefaultSize, pOMVGVladFlavorChoice_NChoices, pOMVGVladFlavorChoice_Choices, 0 );
	pOMVGVladFlavorChoice_->SetSelection( 2 );
	pOMVGVladFlavorChoice_->SetToolTip( wxT("VLAD image retrieval: how the image descriptors are normalized. Residual normalization is the OpenMVG default.") );

	fgSizerOMVGPairs->Add( pOMVGVladFlavorChoice_, 0, wxEXPAND | wxALL, 3 );


	sbSizerOMVGPairs->Add( fgSizerOMVGPairs, 1, wxEXPAND | wxALL, 3 );


	bSizerOpenMVGMatching->Add( sbSizerOMVGPairs, 0, wxEXPAND | wxALL, 3 );

	wxStaticBoxSizer* sbSizerOMVGMatching;
	sbSizerOMVGMatching = new wxStaticBoxSizer( new wxStaticBox( pOpenMVGMatchingPanel_, wxID_ANY, wxT("Matching (openMVG_main_ComputeMatches)") ), wxVERTICAL );

	wxFlexGridSizer* fgSizerOMVGMatching;
	fgSizerOMVGMatching = new wxFlexGridSizer( 4, 2, 0, 0 );
	fgSizerOMVGMatching->AddGrowableCol( 1 );
	fgSizerOMVGMatching->SetFlexibleDirection( wxHORIZONTAL );
	fgSizerOMVGMatching->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticTextOMVG7 = new wxStaticText( sbSizerOMVGMatching->GetStaticBox(), wxID_ANY, wxT("Distance ratio:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVG7->Wrap( -1 );
	fgSizerOMVGMatching->Add( m_staticTextOMVG7, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	pOMVGDistanceRatioTextCtrl_ = new wxTextCtrl( sbSizerOMVGMatching->GetStaticBox(), ID_OMVGDISTANCERATIOTEXTCTRL, wxT("0.8"), wxDefaultPosition, wxDefaultSize, 0 );
	pOMVGDistanceRatioTextCtrl_->SetToolTip( wxT("Lowe's ratio test: a match is kept only if the best descriptor distance is below this fraction of the second best. Lower means fewer but more reliable matches. 0.8 is the OpenMVG default, try 0.6 to 0.7 for repetitive scenes.") );

	fgSizerOMVGMatching->Add( pOMVGDistanceRatioTextCtrl_, 0, wxEXPAND | wxALL, 3 );

	m_staticTextOMVG8 = new wxStaticText( sbSizerOMVGMatching->GetStaticBox(), wxID_ANY, wxT("Nearest matching method:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVG8->Wrap( -1 );
	fgSizerOMVGMatching->Add( m_staticTextOMVG8, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	wxString pOMVGNearestMatchingMethodChoice_Choices[] = { wxT("AUTO"), wxT("BRUTEFORCEL2"), wxT("HNSWL2"), wxT("HNSWL1"), wxT("ANNL2"), wxT("GEMML2"), wxT("CASCADEHASHINGL2"), wxT("FASTCASCADEHASHINGL2"), wxT("BRUTEFORCEHAMMING"), wxT("HNSWHAMMING") };
	int pOMVGNearestMatchingMethodChoice_NChoices = sizeof( pOMVGNearestMatchingMethodChoice_Choices ) / sizeof( wxString );
	pOMVGNearestMatchingMethodChoice_ = new wxChoice( sbSizerOMVGMatching->GetStaticBox(), ID_OMVGNEARESTMATCHINGMETHODCHOICE, wxDefaultPosition, wxDefaultSize, pOMVGNearestMatchingMethodChoice_NChoices, pOMVGNearestMatchingMethodChoice_Choices, 0 );
	pOMVGNearestMatchingMethodChoice_->SetSelection( 0 );
	pOMVGNearestMatchingMethodChoice_->SetToolTip( wxT("The algorithm that searches for the nearest descriptors. AUTO picks one from the descriptor type and is a good default. The list only offers what the selected describer allows: L2 methods for scalar descriptors, Hamming methods for the binary ones.") );

	fgSizerOMVGMatching->Add( pOMVGNearestMatchingMethodChoice_, 0, wxEXPAND | wxALL, 3 );

	m_staticTextOMVG9 = new wxStaticText( sbSizerOMVGMatching->GetStaticBox(), wxID_ANY, wxT("Region cache size (0 = load all):"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVG9->Wrap( -1 );
	fgSizerOMVGMatching->Add( m_staticTextOMVG9, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	pOMVGCacheSizeTextCtrl_ = new wxTextCtrl( sbSizerOMVGMatching->GetStaticBox(), ID_OMVGCACHESIZETEXTCTRL, wxT("0"), wxDefaultPosition, wxDefaultSize, 0 );
	pOMVGCacheSizeTextCtrl_->SetToolTip( wxT("How many images' features may be held in memory at once. 0 loads them all, which is the fastest. Set a limit if a large image set exhausts the available memory.") );

	fgSizerOMVGMatching->Add( pOMVGCacheSizeTextCtrl_, 0, wxEXPAND | wxALL, 3 );

	m_staticTextOMVG10 = new wxStaticText( sbSizerOMVGMatching->GetStaticBox(), wxID_ANY, wxT("Pre-emptive feature count (0 = off):"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVG10->Wrap( -1 );
	fgSizerOMVGMatching->Add( m_staticTextOMVG10, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	pOMVGPreemptiveTextCtrl_ = new wxTextCtrl( sbSizerOMVGMatching->GetStaticBox(), ID_OMVGPREEMPTIVETEXTCTRL, wxT("0"), wxDefaultPosition, wxDefaultSize, 0 );
	pOMVGPreemptiveTextCtrl_->SetToolTip( wxT("Pre-emptive matching: first match only the N strongest features of each image, and fully match only the pairs where at least 8% of those match. Saves a lot of time on large image sets with many non-overlapping pairs. The surviving pairs are written to preemptive_pairs.txt. 0 turns it off, 200 is a typical value.") );

	fgSizerOMVGMatching->Add( pOMVGPreemptiveTextCtrl_, 0, wxEXPAND | wxALL, 3 );


	sbSizerOMVGMatching->Add( fgSizerOMVGMatching, 1, wxEXPAND | wxALL, 3 );

	pOMVGMutualCheckBox_ = new wxCheckBox( sbSizerOMVGMatching->GetStaticBox(), ID_OMVGMUTUALCHECKBOX, wxT("Mutual matching only"), wxDefaultPosition, wxDefaultSize, 0 );
	pOMVGMutualCheckBox_->SetToolTip( wxT("Keep a match only if it also passes the distance ratio test when matching in the other direction. Gives fewer but more reliable matches. Almost free with GEMML2, the other matchers have to match each pair a second time.") );

	sbSizerOMVGMatching->Add( pOMVGMutualCheckBox_, 0, wxALL, 3 );


	bSizerOpenMVGMatching->Add( sbSizerOMVGMatching, 0, wxEXPAND | wxALL, 3 );

	wxStaticBoxSizer* sbSizerOMVGFilter;
	sbSizerOMVGFilter = new wxStaticBoxSizer( new wxStaticBox( pOpenMVGMatchingPanel_, wxID_ANY, wxT("Geometric filtering (openMVG_main_GeometricFilter)") ), wxVERTICAL );

	wxBoxSizer* bSizerOMVGFilter;
	bSizerOMVGFilter = new wxBoxSizer( wxVERTICAL );

	pOMVGFundamentalCheckBox_ = new wxCheckBox( sbSizerOMVGFilter->GetStaticBox(), ID_OMVGFUNDAMENTALCHECKBOX, wxT("Fundamental matrix (matches.f.txt)"), wxDefaultPosition, wxDefaultSize, 0 );
	pOMVGFundamentalCheckBox_->SetValue(true);
	pOMVGFundamentalCheckBox_->SetToolTip( wxT("Filter the putative matches with a robustly estimated fundamental matrix and write matches.f.txt. The incremental triangulation methods need this file.") );

	bSizerOMVGFilter->Add( pOMVGFundamentalCheckBox_, 0, wxALL, 3 );

	pOMVGEssentialCheckBox_ = new wxCheckBox( sbSizerOMVGFilter->GetStaticBox(), ID_OMVGESSENTIALCHECKBOX, wxT("Essential matrix (matches.e.txt)"), wxDefaultPosition, wxDefaultSize, 0 );
	pOMVGEssentialCheckBox_->SetValue(true);
	pOMVGEssentialCheckBox_->SetToolTip( wxT("Filter the putative matches with a robustly estimated essential matrix and write matches.e.txt. The global triangulation method needs this file.") );

	bSizerOMVGFilter->Add( pOMVGEssentialCheckBox_, 0, wxALL, 3 );

	pOMVGHomographyCheckBox_ = new wxCheckBox( sbSizerOMVGFilter->GetStaticBox(), ID_OMVGHOMOGRAPHYCHECKBOX, wxT("Homography matrix (matches.h.txt)"), wxDefaultPosition, wxDefaultSize, 0 );
	pOMVGHomographyCheckBox_->SetValue(true);
	pOMVGHomographyCheckBox_->SetToolTip( wxT("Filter the putative matches with a robustly estimated homography and write matches.h.txt. Useful for planar scenes; no triangulation method reads it.") );

	bSizerOMVGFilter->Add( pOMVGHomographyCheckBox_, 0, wxALL, 3 );

	pOMVGGuidedMatchingCheckBox_ = new wxCheckBox( sbSizerOMVGFilter->GetStaticBox(), ID_OMVGGUIDEDMATCHINGCHECKBOX, wxT("Guided matching"), wxDefaultPosition, wxDefaultSize, 0 );
	pOMVGGuidedMatchingCheckBox_->SetToolTip( wxT("Once a model has been estimated, look for further matches that agree with it. Recovers matches the ratio test threw away, at the cost of a slower filtering step.") );

	bSizerOMVGFilter->Add( pOMVGGuidedMatchingCheckBox_, 0, wxALL, 3 );


	sbSizerOMVGFilter->Add( bSizerOMVGFilter, 1, wxEXPAND | wxALL, 3 );


	bSizerOpenMVGMatching->Add( sbSizerOMVGFilter, 0, wxEXPAND | wxALL, 3 );


	pOpenMVGMatchingPanel_->SetSizer( bSizerOpenMVGMatching );
	pOpenMVGMatchingPanel_->Layout();
	bSizerOpenMVGMatching->Fit( pOpenMVGMatchingPanel_ );
	pMatchingEngineChoicebook_->AddPage( pOpenMVGMatchingPanel_, wxT("OpenMVG"), false );
	pColmapCMPanel_ = new wxPanel( pMatchingEngineChoicebook_, ID_COLMAPCMPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizerColmapCM;
	bSizerColmapCM = new wxBoxSizer( wxVERTICAL );

	wxStaticBoxSizer* sbSizerColmapCM;
	sbSizerColmapCM = new wxStaticBoxSizer( new wxStaticBox( pColmapCMPanel_, wxID_ANY, wxT("COLMAP (feature_extractor + matcher)") ), wxVERTICAL );

	wxFlexGridSizer* fgSizerColmapCM;
	fgSizerColmapCM = new wxFlexGridSizer( 4, 2, 0, 0 );
	fgSizerColmapCM->AddGrowableCol( 1 );
	fgSizerColmapCM->SetFlexibleDirection( wxHORIZONTAL );
	fgSizerColmapCM->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticTextColmapCM1 = new wxStaticText( sbSizerColmapCM->GetStaticBox(), wxID_ANY, wxT("Camera model:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextColmapCM1->Wrap( -1 );
	fgSizerColmapCM->Add( m_staticTextColmapCM1, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	wxString pColmapCMCameraModelChoice_Choices[] = { wxT("SIMPLE_PINHOLE"), wxT("PINHOLE"), wxT("SIMPLE_RADIAL"), wxT("RADIAL"), wxT("OPENCV") };
	int pColmapCMCameraModelChoice_NChoices = sizeof( pColmapCMCameraModelChoice_Choices ) / sizeof( wxString );
	pColmapCMCameraModelChoice_ = new wxChoice( sbSizerColmapCM->GetStaticBox(), ID_COLMAPCMCAMERAMODELCHOICE, wxDefaultPosition, wxDefaultSize, pColmapCMCameraModelChoice_NChoices, pColmapCMCameraModelChoice_Choices, 0 );
	pColmapCMCameraModelChoice_->SetSelection( 2 );
	pColmapCMCameraModelChoice_->SetToolTip( wxT("The camera model colmap feature_extractor assumes (--ImageReader.camera_model). SIMPLE_RADIAL is COLMAP's own default and works for most cameras; use OPENCV for strong lens distortion.") );

	fgSizerColmapCM->Add( pColmapCMCameraModelChoice_, 0, wxEXPAND | wxALL, 3 );

	m_staticTextColmapCM2 = new wxStaticText( sbSizerColmapCM->GetStaticBox(), wxID_ANY, wxT("Matcher:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextColmapCM2->Wrap( -1 );
	fgSizerColmapCM->Add( m_staticTextColmapCM2, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	wxString pColmapCMMatcherChoice_Choices[] = { wxT("Exhaustive"), wxT("Sequential") };
	int pColmapCMMatcherChoice_NChoices = sizeof( pColmapCMMatcherChoice_Choices ) / sizeof( wxString );
	pColmapCMMatcherChoice_ = new wxChoice( sbSizerColmapCM->GetStaticBox(), ID_COLMAPCMMATCHERCHOICE, wxDefaultPosition, wxDefaultSize, pColmapCMMatcherChoice_NChoices, pColmapCMMatcherChoice_Choices, 0 );
	pColmapCMMatcherChoice_->SetSelection( 0 );
	pColmapCMMatcherChoice_->SetToolTip( wxT("Which colmap matcher runs: exhaustive_matcher tries every image pair, the safe choice for an unordered set of photos; sequential_matcher only matches nearby images, much faster for a video or a sequence shot in order.") );

	fgSizerColmapCM->Add( pColmapCMMatcherChoice_, 0, wxEXPAND | wxALL, 3 );

	m_staticTextColmapCM3 = new wxStaticText( sbSizerColmapCM->GetStaticBox(), wxID_ANY, wxEmptyString, wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextColmapCM3->Wrap( -1 );
	fgSizerColmapCM->Add( m_staticTextColmapCM3, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	pColmapCMSingleCameraCheckBox_ = new wxCheckBox( sbSizerColmapCM->GetStaticBox(), ID_COLMAPCMSINGLECAMERACHECKBOX, wxT("All images share one camera"), wxDefaultPosition, wxDefaultSize, 0 );
	pColmapCMSingleCameraCheckBox_->SetToolTip( wxT("All photos were taken with the same camera and lens, so colmap can assume one shared intrinsic calibration (--ImageReader.single_camera) instead of estimating one per image.") );

	fgSizerColmapCM->Add( pColmapCMSingleCameraCheckBox_, 0, wxEXPAND | wxALL, 3 );

	m_staticTextColmapCM4 = new wxStaticText( sbSizerColmapCM->GetStaticBox(), wxID_ANY, wxT("Max features:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextColmapCM4->Wrap( -1 );
	fgSizerColmapCM->Add( m_staticTextColmapCM4, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	pColmapCMMaxFeaturesTextCtrl_ = new wxTextCtrl( sbSizerColmapCM->GetStaticBox(), ID_COLMAPCMMAXFEATURESTEXTCTRL, wxT("8192"), wxDefaultPosition, wxDefaultSize, 0 );
	pColmapCMMaxFeaturesTextCtrl_->SetToolTip( wxT("Maximum number of SIFT features colmap extracts per image (--SiftExtraction.max_num_features).") );

	fgSizerColmapCM->Add( pColmapCMMaxFeaturesTextCtrl_, 0, wxEXPAND | wxALL, 3 );


	sbSizerColmapCM->Add( fgSizerColmapCM, 1, wxEXPAND | wxALL, 3 );


	bSizerColmapCM->Add( sbSizerColmapCM, 0, wxEXPAND | wxALL, 3 );


	pColmapCMPanel_->SetSizer( bSizerColmapCM );
	pColmapCMPanel_->Layout();
	bSizerColmapCM->Fit( pColmapCMPanel_ );
	pMatchingEngineChoicebook_->AddPage( pColmapCMPanel_, wxT("COLMAP"), false );
	bSizer36->Add( pMatchingEngineChoicebook_, 1, wxEXPAND | wxALL, 3 );

	wxStaticBoxSizer* sbSizer22;
	sbSizer22 = new wxStaticBoxSizer( new wxStaticBox( pComputeMatchesDialogPanel_, wxID_ANY, wxT("Camera model") ), wxVERTICAL );

	wxString pCameraModelChoice_Choices[] = { wxT("Pinhole"), wxT("Pinhole radial 1"), wxT("Pinhole radial 3"), wxT("Pinhole brown 2"), wxT("Pinhole Fisheye") };
	int pCameraModelChoice_NChoices = sizeof( pCameraModelChoice_Choices ) / sizeof( wxString );
	pCameraModelChoice_ = new wxChoice( sbSizer22->GetStaticBox(), ID_CAMERAMODELCHOICE, wxDefaultPosition, wxDefaultSize, pCameraModelChoice_NChoices, pCameraModelChoice_Choices, 0 );
	pCameraModelChoice_->SetSelection( 2 );
	sbSizer22->Add( pCameraModelChoice_, 0, wxALL, 3 );


	bSizer36->Add( sbSizer22, 0, wxALL|wxEXPAND, 3 );

	m_sdbSizer3 = new wxStdDialogButtonSizer();
	m_sdbSizer3OK = new wxButton( pComputeMatchesDialogPanel_, wxID_OK );
	m_sdbSizer3->AddButton( m_sdbSizer3OK );
	m_sdbSizer3Cancel = new wxButton( pComputeMatchesDialogPanel_, wxID_CANCEL );
	m_sdbSizer3->AddButton( m_sdbSizer3Cancel );
	m_sdbSizer3->Realize();

	bSizer36->Add( m_sdbSizer3, 0, wxALL|wxEXPAND, 3 );


	pComputeMatchesDialogPanel_->SetSizer( bSizer36 );
	pComputeMatchesDialogPanel_->Layout();
	bSizer36->Fit( pComputeMatchesDialogPanel_ );
	bSizer35->Add( pComputeMatchesDialogPanel_, 1, wxEXPAND, 5 );


	this->SetSizer( bSizer35 );
	this->Layout();
	bSizer35->Fit( this );

	this->Centre( wxBOTH );
}

Regard3DComputeMatchesDialogBase::~Regard3DComputeMatchesDialogBase()
{
}

BEGIN_EVENT_TABLE( Regard3DTriangulationDialogBase, wxDialog )
	EVT_INIT_DIALOG( Regard3DTriangulationDialogBase::_wxFB_OnInitDialog )
	EVT_LIST_COL_CLICK( ID_TINITIALIMAGEPAIRLISTCTRL, Regard3DTriangulationDialogBase::_wxFB_OnTInitialImagePairColClick )
	EVT_LIST_ITEM_DESELECTED( ID_TINITIALIMAGEPAIRLISTCTRL, Regard3DTriangulationDialogBase::_wxFB_OnTInitialImagePairItemDeselected )
	EVT_LIST_ITEM_SELECTED( ID_TINITIALIMAGEPAIRLISTCTRL, Regard3DTriangulationDialogBase::_wxFB_OnTInitialImagePairItemSelected )
	EVT_CHECKBOX( ID_TPREVIEWWITHMATCHESCHECKBOX, Regard3DTriangulationDialogBase::_wxFB_OnTPreviewWithMatchesCheckBox )
END_EVENT_TABLE()

Regard3DTriangulationDialogBase::Regard3DTriangulationDialogBase( wxWindow* parent, wxWindowID id, const wxString& title, const wxPoint& pos, const wxSize& size, long style ) : wxDialog( parent, id, title, pos, size, style )
{
	this->SetSizeHints( wxSize( 200,200 ), wxDefaultSize );

	wxBoxSizer* bSizer38;
	bSizer38 = new wxBoxSizer( wxVERTICAL );

	pTriangulationPanel_ = new wxPanel( this, ID_TRIANGULATIONPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer39;
	bSizer39 = new wxBoxSizer( wxVERTICAL );

	wxStaticBoxSizer* sbSizer4;
	sbSizer4 = new wxStaticBoxSizer( new wxStaticBox( pTriangulationPanel_, wxID_ANY, wxT("Triangulation parameters") ), wxVERTICAL );

	wxBoxSizer* bSizer55;
	bSizer55 = new wxBoxSizer( wxVERTICAL );

	wxString pTriEngineRadioBox_Choices[] = { wxT("Regard3D (built-in)"), wxT("OpenMVG (external programs)"), wxT("COLMAP (external programs)") };
	int pTriEngineRadioBox_NChoices = sizeof( pTriEngineRadioBox_Choices ) / sizeof( wxString );
	pTriEngineRadioBox_ = new wxRadioBox( sbSizer4->GetStaticBox(), ID_TRIENGINERADIOBOX, wxT("Triangulation engine"), wxDefaultPosition, wxDefaultSize, pTriEngineRadioBox_NChoices, pTriEngineRadioBox_Choices, 2, wxRA_SPECIFY_COLS );
	pTriEngineRadioBox_->SetSelection( 1 );
	pTriEngineRadioBox_->SetToolTip( wxT("Who does the reconstruction. The three methods above mean the same either way: they are openMVG_main_SfM's INCREMENTALV2, INCREMENTAL and GLOBAL engines.") );

	bSizer55->Add( pTriEngineRadioBox_, 0, wxEXPAND | wxALL, 3 );

	pTriangulationChoicebook_ = new wxChoicebook( sbSizer4->GetStaticBox(), ID_TRIANGULATIONCHOICEBOOK, wxDefaultPosition, wxDefaultSize, wxCHB_DEFAULT );
	pIncrementalSFMPanel_ = new wxPanel( pTriangulationChoicebook_, ID_INCREMENTALSFMPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer61;
	bSizer61 = new wxBoxSizer( wxVERTICAL );

	wxString pIncrSFMInitRadioBox_Choices[] = { wxT("Use image pair with highest matches"), wxT("Stellar initialization"), wxT("Automatic pair selection"), wxT("Use existing camera poses") };
	int pIncrSFMInitRadioBox_NChoices = sizeof( pIncrSFMInitRadioBox_Choices ) / sizeof( wxString );
	pIncrSFMInitRadioBox_ = new wxRadioBox( pIncrementalSFMPanel_, ID_INCRSFMINITRADIOBOX, wxT("Scene initializer"), wxDefaultPosition, wxDefaultSize, pIncrSFMInitRadioBox_NChoices, pIncrSFMInitRadioBox_Choices, 1, wxRA_SPECIFY_COLS );
	pIncrSFMInitRadioBox_->SetSelection( 0 );
	bSizer61->Add( pIncrSFMInitRadioBox_, 0, wxALL, 5 );


	pIncrementalSFMPanel_->SetSizer( bSizer61 );
	pIncrementalSFMPanel_->Layout();
	bSizer61->Fit( pIncrementalSFMPanel_ );
	pTriangulationChoicebook_->AddPage( pIncrementalSFMPanel_, wxT("Incremental Structure from Motion"), false );
	pIncrementalSFMOldPanel_ = new wxPanel( pTriangulationChoicebook_, ID_INCREMENTALSFMOLDPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer62;
	bSizer62 = new wxBoxSizer( wxVERTICAL );

	pTIncrementalMethodBoxSizer_ = new wxStaticBoxSizer( new wxStaticBox( pIncrementalSFMOldPanel_, ID_TINCREMENTALMETHODBOXSIZER, wxT("Initial image pair for incremental method") ), wxVERTICAL );

	pIncrementalMethodBoxSplitter_ = new wxSplitterWindow( pTIncrementalMethodBoxSizer_->GetStaticBox(), ID_INCREMENTALMETHODBOXSPLITTER, wxDefaultPosition, wxDefaultSize, wxSP_3D );
	pIncrementalMethodBoxSplitter_->Connect( wxEVT_IDLE, wxIdleEventHandler( Regard3DTriangulationDialogBase::pIncrementalMethodBoxSplitter_OnIdle ), NULL, this );

	pIncrementalMethodBoxLeftPanel_ = new wxPanel( pIncrementalMethodBoxSplitter_, ID_INCREMENTALMETHODBOXLEFTPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer45;
	bSizer45 = new wxBoxSizer( wxVERTICAL );

	pTInitialImagePairListCtrl_ = new wxListCtrl( pIncrementalMethodBoxLeftPanel_, ID_TINITIALIMAGEPAIRLISTCTRL, wxDefaultPosition, wxDefaultSize, wxLC_REPORT|wxLC_SINGLE_SEL );
	pTInitialImagePairListCtrl_->SetMinSize( wxSize( 400,200 ) );

	bSizer45->Add( pTInitialImagePairListCtrl_, 1, wxALL|wxEXPAND, 3 );


	pIncrementalMethodBoxLeftPanel_->SetSizer( bSizer45 );
	pIncrementalMethodBoxLeftPanel_->Layout();
	bSizer45->Fit( pIncrementalMethodBoxLeftPanel_ );
	pIncrementalMethodBoxRightPanel_ = new wxPanel( pIncrementalMethodBoxSplitter_, ID_INCREMENTALMETHODBOXRIGHTPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer9;
	bSizer9 = new wxBoxSizer( wxVERTICAL );

	pPreviewCanvas_ = new PreviewCanvas(pIncrementalMethodBoxRightPanel_);
	pPreviewCanvas_->SetMinSize( wxSize( 400,-1 ) );

	bSizer9->Add( pPreviewCanvas_, 1, wxALL|wxEXPAND, 3 );

	wxBoxSizer* bSizer24;
	bSizer24 = new wxBoxSizer( wxHORIZONTAL );

	pTPreviewWithMatchesCheckBox_ = new wxCheckBox( pIncrementalMethodBoxRightPanel_, ID_TPREVIEWWITHMATCHESCHECKBOX, wxT("Show Matches"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer24->Add( pTPreviewWithMatchesCheckBox_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	bSizer24->Add( 0, 0, 1, wxEXPAND, 5 );


	bSizer9->Add( bSizer24, 0, wxEXPAND, 5 );


	pIncrementalMethodBoxRightPanel_->SetSizer( bSizer9 );
	pIncrementalMethodBoxRightPanel_->Layout();
	bSizer9->Fit( pIncrementalMethodBoxRightPanel_ );
	pIncrementalMethodBoxSplitter_->SplitVertically( pIncrementalMethodBoxLeftPanel_, pIncrementalMethodBoxRightPanel_, 0 );
	pTIncrementalMethodBoxSizer_->Add( pIncrementalMethodBoxSplitter_, 1, wxEXPAND, 5 );


	bSizer62->Add( pTIncrementalMethodBoxSizer_, 1, wxALL|wxEXPAND, 3 );


	pIncrementalSFMOldPanel_->SetSizer( bSizer62 );
	pIncrementalSFMOldPanel_->Layout();
	bSizer62->Fit( pIncrementalSFMOldPanel_ );
	pTriangulationChoicebook_->AddPage( pIncrementalSFMOldPanel_, wxT("Old Incremental Structure from Motion"), false );
	pGlobalSFMPanel_ = new wxPanel( pTriangulationChoicebook_, ID_PGLOBALSFMPANEL_, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer63;
	bSizer63 = new wxBoxSizer( wxVERTICAL );

	pTGlobalMethodBoxSizer_ = new wxStaticBoxSizer( new wxStaticBox( pGlobalSFMPanel_, ID_TGLOBALMETHODBOXSIZER, wxT("Global method parameters") ), wxHORIZONTAL );

	wxString pTGlobalRotAvgMethodRatioBox_Choices[] = { wxT(" L1 rotation averaging (Chatterjee)"), wxT("L2 rotation averaging (Martinec)") };
	int pTGlobalRotAvgMethodRatioBox_NChoices = sizeof( pTGlobalRotAvgMethodRatioBox_Choices ) / sizeof( wxString );
	pTGlobalRotAvgMethodRatioBox_ = new wxRadioBox( pTGlobalMethodBoxSizer_->GetStaticBox(), ID_TGLOBALROTAVGMETHODRATIOBOX, wxT("Rotation averaging method"), wxDefaultPosition, wxDefaultSize, pTGlobalRotAvgMethodRatioBox_NChoices, pTGlobalRotAvgMethodRatioBox_Choices, 1, wxRA_SPECIFY_COLS );
	pTGlobalRotAvgMethodRatioBox_->SetSelection( 1 );
	pTGlobalMethodBoxSizer_->Add( pTGlobalRotAvgMethodRatioBox_, 0, wxALL, 3 );

	wxString pTGlobalTranslAvgMethodRadioBox_Choices[] = { wxT("L1 minimization"), wxT("L2 minimization of sum of squared Chordal distances"), wxT("SoftL1 minimization") };
	int pTGlobalTranslAvgMethodRadioBox_NChoices = sizeof( pTGlobalTranslAvgMethodRadioBox_Choices ) / sizeof( wxString );
	pTGlobalTranslAvgMethodRadioBox_ = new wxRadioBox( pTGlobalMethodBoxSizer_->GetStaticBox(), ID_TGLOBALTRANSLAVGMETHODRADIOBOX, wxT("Translation averaging method"), wxDefaultPosition, wxDefaultSize, pTGlobalTranslAvgMethodRadioBox_NChoices, pTGlobalTranslAvgMethodRadioBox_Choices, 1, wxRA_SPECIFY_COLS );
	pTGlobalTranslAvgMethodRadioBox_->SetSelection( 2 );
	pTGlobalMethodBoxSizer_->Add( pTGlobalTranslAvgMethodRadioBox_, 0, wxALL, 3 );


	bSizer63->Add( pTGlobalMethodBoxSizer_, 0, wxALL|wxEXPAND, 3 );


	pGlobalSFMPanel_->SetSizer( bSizer63 );
	pGlobalSFMPanel_->Layout();
	bSizer63->Fit( pGlobalSFMPanel_ );
	pTriangulationChoicebook_->AddPage( pGlobalSFMPanel_, wxT("Global Structure from Motion"), false );
	bSizer55->Add( pTriangulationChoicebook_, 1, wxEXPAND | wxALL, 3 );

	wxStaticBoxSizer* sbSizerCameraParams_;
	sbSizerCameraParams_ = new wxStaticBoxSizer( new wxStaticBox( sbSizer4->GetStaticBox(), wxID_ANY, wxT("Camera parameters") ), wxVERTICAL );

	wxFlexGridSizer* fgSizerCameraParams;
	fgSizerCameraParams = new wxFlexGridSizer( 3, 2, 0, 0 );
	fgSizerCameraParams->AddGrowableCol( 1 );
	fgSizerCameraParams->SetFlexibleDirection( wxHORIZONTAL );
	fgSizerCameraParams->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticTextOMVGTri1 = new wxStaticText( sbSizerCameraParams_->GetStaticBox(), wxID_ANY, wxT("Intrinsics to refine:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVGTri1->Wrap( -1 );
	fgSizerCameraParams->Add( m_staticTextOMVGTri1, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	wxString pOMVGIntrinsicRefinementChoice_Choices[] = { wxT("All"), wxT("Focal length"), wxT("Principal point"), wxT("Distortion"), wxT("Focal length + principal point"), wxT("Focal length + distortion"), wxT("Principal point + distortion") };
	int pOMVGIntrinsicRefinementChoice_NChoices = sizeof( pOMVGIntrinsicRefinementChoice_Choices ) / sizeof( wxString );
	pOMVGIntrinsicRefinementChoice_ = new wxChoice( sbSizerCameraParams_->GetStaticBox(), ID_OMVGINTRINSICREFINEMENTCHOICE, wxDefaultPosition, wxDefaultSize, pOMVGIntrinsicRefinementChoice_NChoices, pOMVGIntrinsicRefinementChoice_Choices, 0 );
	pOMVGIntrinsicRefinementChoice_->SetSelection( 0 );
	pOMVGIntrinsicRefinementChoice_->SetToolTip( wxT("Which camera intrinsics bundle adjustment may change. Restrict this when the calibration is known and should be kept. Clear \"Refine camera intrinsics\" to hold all of them fixed.") );

	fgSizerCameraParams->Add( pOMVGIntrinsicRefinementChoice_, 0, wxEXPAND | wxALL, 3 );

	m_staticTextOMVGTri2 = new wxStaticText( sbSizerCameraParams_->GetStaticBox(), wxID_ANY, wxT("Extrinsics to refine:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVGTri2->Wrap( -1 );
	fgSizerCameraParams->Add( m_staticTextOMVGTri2, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	wxString pOMVGExtrinsicRefinementChoice_Choices[] = { wxT("All"), wxT("None") };
	int pOMVGExtrinsicRefinementChoice_NChoices = sizeof( pOMVGExtrinsicRefinementChoice_Choices ) / sizeof( wxString );
	pOMVGExtrinsicRefinementChoice_ = new wxChoice( sbSizerCameraParams_->GetStaticBox(), ID_OMVGEXTRINSICREFINEMENTCHOICE, wxDefaultPosition, wxDefaultSize, pOMVGExtrinsicRefinementChoice_NChoices, pOMVGExtrinsicRefinementChoice_Choices, 0 );
	pOMVGExtrinsicRefinementChoice_->SetSelection( 0 );
	pOMVGExtrinsicRefinementChoice_->SetToolTip( wxT("Which camera poses bundle adjustment may change. None keeps the poses as the initializer produced them. Only the incremental method above reads this; the old incremental and the global one always adjust the poses.") );

	fgSizerCameraParams->Add( pOMVGExtrinsicRefinementChoice_, 0, wxEXPAND | wxALL, 3 );

	m_staticTextOMVGTri5 = new wxStaticText( sbSizerCameraParams_->GetStaticBox(), wxID_ANY, wxT("Camera model for unknown intrinsics:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVGTri5->Wrap( -1 );
	fgSizerCameraParams->Add( m_staticTextOMVGTri5, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	wxString pOMVGSfMCameraModelChoice_Choices[] = { wxT("Pinhole"), wxT("Pinhole radial 1"), wxT("Pinhole radial 3"), wxT("Pinhole brown 2"), wxT("Pinhole Fisheye") };
	int pOMVGSfMCameraModelChoice_NChoices = sizeof( pOMVGSfMCameraModelChoice_Choices ) / sizeof( wxString );
	pOMVGSfMCameraModelChoice_ = new wxChoice( sbSizerCameraParams_->GetStaticBox(), ID_OMVGSFMCAMERAMODELCHOICE, wxDefaultPosition, wxDefaultSize, pOMVGSfMCameraModelChoice_NChoices, pOMVGSfMCameraModelChoice_Choices, 0 );
	pOMVGSfMCameraModelChoice_->SetSelection( 2 );
	pOMVGSfMCameraModelChoice_->SetToolTip( wxT("The camera model given to views whose intrinsics are unknown. Regard3D writes intrinsics for every view when it creates the scene, so this rarely applies.") );

	fgSizerCameraParams->Add( pOMVGSfMCameraModelChoice_, 0, wxEXPAND | wxALL, 3 );


	sbSizerCameraParams_->Add( fgSizerCameraParams, 1, wxEXPAND | wxALL, 3 );


	bSizer55->Add( sbSizerCameraParams_, 0, wxEXPAND | wxALL, 3 );

	wxStaticBoxSizer* sbSizerReconstruction_;
	sbSizerReconstruction_ = new wxStaticBoxSizer( new wxStaticBox( sbSizer4->GetStaticBox(), wxID_ANY, wxT("Reconstruction options") ), wxVERTICAL );

	wxFlexGridSizer* fgSizerReconstruction;
	fgSizerReconstruction = new wxFlexGridSizer( 3, 2, 0, 0 );
	fgSizerReconstruction->AddGrowableCol( 1 );
	fgSizerReconstruction->SetFlexibleDirection( wxHORIZONTAL );
	fgSizerReconstruction->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticTextOMVGTri3 = new wxStaticText( sbSizerReconstruction_->GetStaticBox(), wxID_ANY, wxT("Triangulation method:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVGTri3->Wrap( -1 );
	fgSizerReconstruction->Add( m_staticTextOMVGTri3, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	wxString pOMVGTriangulationMethodChoice_Choices[] = { wxT("Direct linear transform"), wxT("L1 angular"), wxT("L-infinity angular"), wxT("Inverse depth weighted midpoint") };
	int pOMVGTriangulationMethodChoice_NChoices = sizeof( pOMVGTriangulationMethodChoice_Choices ) / sizeof( wxString );
	pOMVGTriangulationMethodChoice_ = new wxChoice( sbSizerReconstruction_->GetStaticBox(), ID_OMVGTRIANGULATIONMETHODCHOICE, wxDefaultPosition, wxDefaultSize, pOMVGTriangulationMethodChoice_NChoices, pOMVGTriangulationMethodChoice_Choices, 0 );
	pOMVGTriangulationMethodChoice_->SetSelection( 3 );
	pOMVGTriangulationMethodChoice_->SetToolTip( wxT("How a 3D point is computed from its observations. Inverse depth weighted midpoint is OpenMVG's default and the most robust one; direct linear transform is the classic, cheaper method.") );

	fgSizerReconstruction->Add( pOMVGTriangulationMethodChoice_, 0, wxEXPAND | wxALL, 3 );

	m_staticTextOMVGTri4 = new wxStaticText( sbSizerReconstruction_->GetStaticBox(), wxID_ANY, wxT("Resection method:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVGTri4->Wrap( -1 );
	fgSizerReconstruction->Add( m_staticTextOMVGTri4, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	wxString pOMVGResectionMethodChoice_Choices[] = { wxT("Direct linear transform (6 points)"), wxT("P3P Ke CVPR17"), wxT("P3P Kneip CVPR11"), wxT("P3P Nordberg ECCV18"), wxT("UP2P Kukelova ACCV10 (upright camera)") };
	int pOMVGResectionMethodChoice_NChoices = sizeof( pOMVGResectionMethodChoice_Choices ) / sizeof( wxString );
	pOMVGResectionMethodChoice_ = new wxChoice( sbSizerReconstruction_->GetStaticBox(), ID_OMVGRESECTIONMETHODCHOICE, wxDefaultPosition, wxDefaultSize, pOMVGResectionMethodChoice_NChoices, pOMVGResectionMethodChoice_Choices, 0 );
	pOMVGResectionMethodChoice_->SetSelection( 3 );
	pOMVGResectionMethodChoice_->SetToolTip( wxT("How the pose of a newly added image is estimated. P3P Nordberg is OpenMVG's default. The 6 point transform ignores the known intrinsics, and UP2P assumes an upright camera.") );

	fgSizerReconstruction->Add( pOMVGResectionMethodChoice_, 0, wxEXPAND | wxALL, 3 );

	m_staticTextOMVGTri6 = new wxStaticText( sbSizerReconstruction_->GetStaticBox(), wxID_ANY, wxT("Matches to use:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOMVGTri6->Wrap( -1 );
	fgSizerReconstruction->Add( m_staticTextOMVGTri6, 0, wxALIGN_CENTER_VERTICAL | wxALL, 3 );

	wxString pOMVGMatchesFileChoice_Choices[] = { wxT("Automatic (from the method)"), wxT("Fundamental (matches.f.txt)"), wxT("Essential (matches.e.txt)"), wxT("Homography (matches.h.txt)") };
	int pOMVGMatchesFileChoice_NChoices = sizeof( pOMVGMatchesFileChoice_Choices ) / sizeof( wxString );
	pOMVGMatchesFileChoice_ = new wxChoice( sbSizerReconstruction_->GetStaticBox(), ID_OMVGMATCHESFILECHOICE, wxDefaultPosition, wxDefaultSize, pOMVGMatchesFileChoice_NChoices, pOMVGMatchesFileChoice_Choices, 0 );
	pOMVGMatchesFileChoice_->SetSelection( 0 );
	pOMVGMatchesFileChoice_->SetToolTip( wxT("Which filtered matches the reconstruction is built from. Automatic uses matches.e.txt for the global method and matches.f.txt for the incremental ones, which is what each of them expects.") );

	fgSizerReconstruction->Add( pOMVGMatchesFileChoice_, 0, wxEXPAND | wxALL, 3 );


	sbSizerReconstruction_->Add( fgSizerReconstruction, 1, wxEXPAND | wxALL, 3 );


	bSizer55->Add( sbSizerReconstruction_, 0, wxEXPAND | wxALL, 3 );

	wxBoxSizer* bSizer60;
	bSizer60 = new wxBoxSizer( wxVERTICAL );


	bSizer60->Add( 0, 0, 1, wxEXPAND, 5 );

	pTRefineCameraIntrinsicsCheckBox_ = new wxCheckBox( sbSizer4->GetStaticBox(), ID_TREFINECAMERAINTRINSICSCHECKBOX, wxT("Refine camera intrinsics"), wxDefaultPosition, wxDefaultSize, 0 );
	pTRefineCameraIntrinsicsCheckBox_->SetValue(true);
	bSizer60->Add( pTRefineCameraIntrinsicsCheckBox_, 0, wxALL, 3 );

	pUseGPSCheckBox_ = new wxCheckBox( sbSizer4->GetStaticBox(), ID_USEGPSCHECKBOX, wxT("Use GPS Information to initialize triangulation"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer60->Add( pUseGPSCheckBox_, 0, wxALL, 3 );


	bSizer60->Add( 0, 0, 1, wxEXPAND, 5 );


	bSizer55->Add( bSizer60, 0, wxALL|wxEXPAND, 5 );


	sbSizer4->Add( bSizer55, 0, wxEXPAND, 5 );


	bSizer39->Add( sbSizer4, 1, wxALL|wxEXPAND, 3 );

	m_sdbSizer4 = new wxStdDialogButtonSizer();
	m_sdbSizer4OK = new wxButton( pTriangulationPanel_, wxID_OK );
	m_sdbSizer4->AddButton( m_sdbSizer4OK );
	m_sdbSizer4Cancel = new wxButton( pTriangulationPanel_, wxID_CANCEL );
	m_sdbSizer4->AddButton( m_sdbSizer4Cancel );
	m_sdbSizer4->Realize();

	bSizer39->Add( m_sdbSizer4, 0, wxALL|wxEXPAND, 3 );


	pTriangulationPanel_->SetSizer( bSizer39 );
	pTriangulationPanel_->Layout();
	bSizer39->Fit( pTriangulationPanel_ );
	bSizer38->Add( pTriangulationPanel_, 1, wxEXPAND, 3 );


	this->SetSizer( bSizer38 );
	this->Layout();
	bSizer38->Fit( this );

	this->Centre( wxBOTH );
}

Regard3DTriangulationDialogBase::~Regard3DTriangulationDialogBase()
{
}

BEGIN_EVENT_TABLE( Regard3DMatchingResultsDialogBase, wxDialog )
	EVT_INIT_DIALOG( Regard3DMatchingResultsDialogBase::_wxFB_OnInitDialog )
	EVT_LIST_COL_CLICK( ID_IMAGELISTCTRL, Regard3DMatchingResultsDialogBase::_wxFB_OnIPImageListColClick )
	EVT_LIST_ITEM_DESELECTED( ID_IMAGELISTCTRL, Regard3DMatchingResultsDialogBase::_wxFB_OnIPImageListItemDeselected )
	EVT_LIST_ITEM_SELECTED( ID_IMAGELISTCTRL, Regard3DMatchingResultsDialogBase::_wxFB_OnIPImageListItemSelected )
	EVT_LIST_KEY_DOWN( ID_IMAGELISTCTRL, Regard3DMatchingResultsDialogBase::_wxFB_OnIPImageListKeyDown )
	EVT_CHECKBOX( ID_IPPREVIEWWITHKEYPOINTSCHECKBOX, Regard3DMatchingResultsDialogBase::_wxFB_OnIPPreviewWithKeypointsCheckBox )
	EVT_BUTTON( ID_IPOPENPREVIEWWINDOW, Regard3DMatchingResultsDialogBase::_wxFB_OnIPOpenPreviewWindow )
	EVT_CHOICE( ID_MATCHESCHOICE, Regard3DMatchingResultsDialogBase::_wxFB_OnMatchesChoice )
	EVT_LIST_COL_CLICK( ID_TINITIALIMAGEPAIRLISTCTRL, Regard3DMatchingResultsDialogBase::_wxFB_OnTInitialImagePairColClick )
	EVT_LIST_ITEM_DESELECTED( ID_TINITIALIMAGEPAIRLISTCTRL, Regard3DMatchingResultsDialogBase::_wxFB_OnTInitialImagePairItemDeselected )
	EVT_LIST_ITEM_SELECTED( ID_TINITIALIMAGEPAIRLISTCTRL, Regard3DMatchingResultsDialogBase::_wxFB_OnTInitialImagePairItemSelected )
	EVT_CHECKBOX( ID_TPREVIEWWITHMATCHESCHECKBOX, Regard3DMatchingResultsDialogBase::_wxFB_OnTPreviewWithMatchesCheckBox )
	EVT_BUTTON( ID_TOPENPREVIEWWINDOW, Regard3DMatchingResultsDialogBase::_wxFB_OnTOpenPreviewWindow )
END_EVENT_TABLE()

Regard3DMatchingResultsDialogBase::Regard3DMatchingResultsDialogBase( wxWindow* parent, wxWindowID id, const wxString& title, const wxPoint& pos, const wxSize& size, long style ) : wxDialog( parent, id, title, pos, size, style )
{
	this->SetSizeHints( wxSize( 1196,570 ), wxDefaultSize );

	wxBoxSizer* bSizer48;
	bSizer48 = new wxBoxSizer( wxVERTICAL );

	pMatchingResultsPanel_ = new wxPanel( this, ID_MATCHINGRESULTSPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer49;
	bSizer49 = new wxBoxSizer( wxVERTICAL );

	pHorizontalSplitter_ = new wxSplitterWindow( pMatchingResultsPanel_, ID_PHORIZONTALSPLITTER_, wxDefaultPosition, wxDefaultSize, wxSP_3D );
	pHorizontalSplitter_->Connect( wxEVT_IDLE, wxIdleEventHandler( Regard3DMatchingResultsDialogBase::pHorizontalSplitter_OnIdle ), NULL, this );

	pKeypointsPanel_ = new wxPanel( pHorizontalSplitter_, ID_KEYPOINTSPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer50;
	bSizer50 = new wxBoxSizer( wxVERTICAL );

	wxStaticBoxSizer* sbSizer19;
	sbSizer19 = new wxStaticBoxSizer( new wxStaticBox( pKeypointsPanel_, wxID_ANY, wxT("Keypoints") ), wxVERTICAL );

	pUpperVerticalSplitter_ = new wxSplitterWindow( sbSizer19->GetStaticBox(), ID_UPPERVERTICALSPLITTER, wxDefaultPosition, wxDefaultSize, wxSP_3D );
	pUpperVerticalSplitter_->Connect( wxEVT_IDLE, wxIdleEventHandler( Regard3DMatchingResultsDialogBase::pUpperVerticalSplitter_OnIdle ), NULL, this );

	pImageListPanel_ = new wxPanel( pUpperVerticalSplitter_, ID_IMAGELISTPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer52;
	bSizer52 = new wxBoxSizer( wxVERTICAL );

	pImageListCtrl_ = new wxListCtrl( pImageListPanel_, ID_IMAGELISTCTRL, wxDefaultPosition, wxDefaultSize, wxLC_NO_SORT_HEADER|wxLC_REPORT );
	pImageListCtrl_->SetMinSize( wxSize( 600,200 ) );

	bSizer52->Add( pImageListCtrl_, 1, wxALL|wxEXPAND, 3 );


	pImageListPanel_->SetSizer( bSizer52 );
	pImageListPanel_->Layout();
	bSizer52->Fit( pImageListPanel_ );
	pKeypointPreviewPanel_ = new wxPanel( pUpperVerticalSplitter_, ID_KEYPOINTPREVIEWPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer53;
	bSizer53 = new wxBoxSizer( wxVERTICAL );

	pIPPreviewCanvas_ = new PreviewCanvas(pKeypointPreviewPanel_);
	pIPPreviewCanvas_->SetMinSize( wxSize( 600,200 ) );

	bSizer53->Add( pIPPreviewCanvas_, 1, wxALL|wxEXPAND, 3 );

	wxBoxSizer* bSizer20;
	bSizer20 = new wxBoxSizer( wxHORIZONTAL );

	pIPPreviewWithKeypointsCheckBox_ = new wxCheckBox( pKeypointPreviewPanel_, ID_IPPREVIEWWITHKEYPOINTSCHECKBOX, wxT("Show Keypoints"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer20->Add( pIPPreviewWithKeypointsCheckBox_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	bSizer20->Add( 0, 0, 1, wxEXPAND, 3 );

	pIPOpenPreviewWindow_ = new wxButton( pKeypointPreviewPanel_, ID_IPOPENPREVIEWWINDOW, wxT("Open Preview Window"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer20->Add( pIPOpenPreviewWindow_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	bSizer53->Add( bSizer20, 0, wxEXPAND, 3 );


	pKeypointPreviewPanel_->SetSizer( bSizer53 );
	pKeypointPreviewPanel_->Layout();
	bSizer53->Fit( pKeypointPreviewPanel_ );
	pUpperVerticalSplitter_->SplitVertically( pImageListPanel_, pKeypointPreviewPanel_, 0 );
	sbSizer19->Add( pUpperVerticalSplitter_, 1, wxEXPAND, 5 );


	bSizer50->Add( sbSizer19, 1, wxALL|wxEXPAND, 3 );


	pKeypointsPanel_->SetSizer( bSizer50 );
	pKeypointsPanel_->Layout();
	bSizer50->Fit( pKeypointsPanel_ );
	pMatchesPanel_ = new wxPanel( pHorizontalSplitter_, ID_MATCHESPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer521;
	bSizer521 = new wxBoxSizer( wxVERTICAL );

	wxStaticBoxSizer* sbSizer20;
	sbSizer20 = new wxStaticBoxSizer( new wxStaticBox( pMatchesPanel_, wxID_ANY, wxT("Matches") ), wxVERTICAL );

	pLowerVerticalSplitter_ = new wxSplitterWindow( sbSizer20->GetStaticBox(), ID_LOWERVERTICALSPLITTER, wxDefaultPosition, wxDefaultSize, wxSP_3D );
	pLowerVerticalSplitter_->Connect( wxEVT_IDLE, wxIdleEventHandler( Regard3DMatchingResultsDialogBase::pLowerVerticalSplitter_OnIdle ), NULL, this );

	pMatchingListPanel_ = new wxPanel( pLowerVerticalSplitter_, ID_MATCHINGLISTPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer57;
	bSizer57 = new wxBoxSizer( wxVERTICAL );

	wxBoxSizer* bSizer62;
	bSizer62 = new wxBoxSizer( wxHORIZONTAL );


	bSizer62->Add( 0, 0, 1, wxEXPAND, 5 );

	m_staticText20 = new wxStaticText( pMatchingListPanel_, wxID_ANY, wxT("Show matches filtered by:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText20->Wrap( -1 );
	bSizer62->Add( m_staticText20, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	wxArrayString pMatchesChoice_Choices;
	pMatchesChoice_ = new wxChoice( pMatchingListPanel_, ID_MATCHESCHOICE, wxDefaultPosition, wxDefaultSize, pMatchesChoice_Choices, 0 );
	pMatchesChoice_->SetSelection( 0 );
	bSizer62->Add( pMatchesChoice_, 0, wxALL, 3 );


	bSizer62->Add( 0, 0, 1, wxEXPAND, 5 );


	bSizer57->Add( bSizer62, 0, wxEXPAND, 3 );

	pTInitialImagePairListCtrl_ = new wxListCtrl( pMatchingListPanel_, ID_TINITIALIMAGEPAIRLISTCTRL, wxDefaultPosition, wxDefaultSize, wxLC_REPORT|wxLC_SINGLE_SEL );
	pTInitialImagePairListCtrl_->SetMinSize( wxSize( 600,200 ) );

	bSizer57->Add( pTInitialImagePairListCtrl_, 1, wxALL|wxEXPAND, 3 );


	pMatchingListPanel_->SetSizer( bSizer57 );
	pMatchingListPanel_->Layout();
	bSizer57->Fit( pMatchingListPanel_ );
	pMatchingPreviewPanel_ = new wxPanel( pLowerVerticalSplitter_, ID_MATCHINGPREVIEWPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer58;
	bSizer58 = new wxBoxSizer( wxVERTICAL );

	pTPreviewCanvas_ = new PreviewCanvas(pMatchingPreviewPanel_);
	pTPreviewCanvas_->SetMinSize( wxSize( 600,200 ) );

	bSizer58->Add( pTPreviewCanvas_, 1, wxALL|wxEXPAND, 3 );

	wxBoxSizer* bSizer24;
	bSizer24 = new wxBoxSizer( wxHORIZONTAL );

	pTPreviewWithMatchesCheckBox_ = new wxCheckBox( pMatchingPreviewPanel_, ID_TPREVIEWWITHMATCHESCHECKBOX, wxT("Show Matches"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer24->Add( pTPreviewWithMatchesCheckBox_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	bSizer24->Add( 0, 0, 1, wxEXPAND, 5 );

	pTOpenPreviewWindow_ = new wxButton( pMatchingPreviewPanel_, ID_TOPENPREVIEWWINDOW, wxT("Open Preview Window"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer24->Add( pTOpenPreviewWindow_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	bSizer58->Add( bSizer24, 0, wxEXPAND, 3 );


	pMatchingPreviewPanel_->SetSizer( bSizer58 );
	pMatchingPreviewPanel_->Layout();
	bSizer58->Fit( pMatchingPreviewPanel_ );
	pLowerVerticalSplitter_->SplitVertically( pMatchingListPanel_, pMatchingPreviewPanel_, 0 );
	sbSizer20->Add( pLowerVerticalSplitter_, 1, wxEXPAND, 5 );


	bSizer521->Add( sbSizer20, 1, wxALL|wxEXPAND, 3 );


	pMatchesPanel_->SetSizer( bSizer521 );
	pMatchesPanel_->Layout();
	bSizer521->Fit( pMatchesPanel_ );
	pHorizontalSplitter_->SplitHorizontally( pKeypointsPanel_, pMatchesPanel_, 0 );
	bSizer49->Add( pHorizontalSplitter_, 1, wxEXPAND, 5 );

	m_sdbSizer5 = new wxStdDialogButtonSizer();
	m_sdbSizer5OK = new wxButton( pMatchingResultsPanel_, wxID_OK );
	m_sdbSizer5->AddButton( m_sdbSizer5OK );
	m_sdbSizer5->Realize();

	bSizer49->Add( m_sdbSizer5, 0, wxALL|wxEXPAND, 3 );


	pMatchingResultsPanel_->SetSizer( bSizer49 );
	pMatchingResultsPanel_->Layout();
	bSizer49->Fit( pMatchingResultsPanel_ );
	bSizer48->Add( pMatchingResultsPanel_, 1, wxEXPAND, 5 );


	this->SetSizer( bSizer48 );
	this->Layout();
	bSizer48->Fit( this );

	this->Centre( wxBOTH );
}

Regard3DMatchingResultsDialogBase::~Regard3DMatchingResultsDialogBase()
{
}

BEGIN_EVENT_TABLE( Regard3DDensificationDialogBase, wxDialog )
	EVT_INIT_DIALOG( Regard3DDensificationDialogBase::_wxFB_OnInitDialog )
	EVT_CHOICE( ID_R3DMVSPRESETCHOICE, Regard3DDensificationDialogBase::_wxFB_OnR3DMVSPresetChoice )
	EVT_CHOICE( ID_R3DMVSOUTLIERFILTERCHOICE, Regard3DDensificationDialogBase::_wxFB_OnR3DMVSOutlierFilterChoice )
	EVT_CHOICE( ID_R3DMVSFLOATINGNOISECHOICE, Regard3DDensificationDialogBase::_wxFB_OnR3DMVSFloatingNoiseChoice )
	EVT_CHOICE( ID_R3DMVSNORMALAGREEMENTCHOICE, Regard3DDensificationDialogBase::_wxFB_OnR3DMVSNormalAgreementChoice )
	EVT_CHOICE( ID_R3DMVSPOINTDENSITYCHOICE, Regard3DDensificationDialogBase::_wxFB_OnR3DMVSPointDensityChoice )
	EVT_CHECKBOX( ID_USECMVSCHECKBOX, Regard3DDensificationDialogBase::_wxFB_OnUseCMVSCheckBox )
	EVT_COMMAND_SCROLL( ID_PMVSLEVELSLIDER, Regard3DDensificationDialogBase::_wxFB_OnPMVSLevelSliderScroll )
	EVT_COMMAND_SCROLL( ID_PMVSCELLSIZESLIDER, Regard3DDensificationDialogBase::_wxFB_OnPMVSCellSizeSliderScroll )
	EVT_COMMAND_SCROLL( ID_PMVSTHRESHOLDSLIDER, Regard3DDensificationDialogBase::_wxFB_OnPMVSThresholdSliderScroll )
	EVT_COMMAND_SCROLL( ID_PMVSWSIZESLIDER, Regard3DDensificationDialogBase::_wxFB_OnPMVSWSizeSliderScroll )
	EVT_COMMAND_SCROLL( ID_PMVSMINIMAGENUMSLIDER, Regard3DDensificationDialogBase::_wxFB_OnPMVSMinImageNumSliderScroll )
	EVT_COMMAND_SCROLL( ID_MVESCALESLIDER, Regard3DDensificationDialogBase::_wxFB_OnMVEScaleSliderScroll )
	EVT_COMMAND_SCROLL( ID_MVEFILTERWIDTHSLIDER, Regard3DDensificationDialogBase::_wxFB_OnMVEFilterWidthSliderScroll )
	EVT_COMMAND_SCROLL( ID_SMVSINPUTSCALESLIDER, Regard3DDensificationDialogBase::_wxFB_OnSMVSInputScaleSliderScroll )
	EVT_COMMAND_SCROLL( ID_SMVSOUTPUTSCALESLIDER, Regard3DDensificationDialogBase::_wxFB_OnSMVSOutputScaleSliderScroll )
	EVT_COMMAND_SCROLL( ID_SMVSSURFACESMOOTHINGFACTORSLIDER, Regard3DDensificationDialogBase::_wxFB_OnSMVSSurfaceSmoothingFactorSliderScroll )
	EVT_COMMAND_SCROLL( ID_COLMAPMAXIMAGESIZESLIDER, Regard3DDensificationDialogBase::_wxFB_OnColmapMaxImageSizeSliderScroll )
	EVT_COMMAND_SCROLL( ID_COLMAPWINDOWRADIUSSLIDER, Regard3DDensificationDialogBase::_wxFB_OnColmapWindowRadiusSliderScroll )
	EVT_COMMAND_SCROLL( ID_COLMAPMAXREPROJERRORSLIDER, Regard3DDensificationDialogBase::_wxFB_OnColmapMaxReprojErrorSliderScroll )
	EVT_COMMAND_SCROLL( ID_OPENMVSRESOLUTIONLEVELSLIDER, Regard3DDensificationDialogBase::_wxFB_OnOpenMVSResolutionLevelSliderScroll )
	EVT_COMMAND_SCROLL( ID_OPENMVSNUMBERVIEWSSLIDER, Regard3DDensificationDialogBase::_wxFB_OnOpenMVSNumberViewsSliderScroll )
	EVT_COMMAND_SCROLL( ID_OPENMVSNUMBERVIEWSFUSESLIDER, Regard3DDensificationDialogBase::_wxFB_OnOpenMVSNumberViewsFuseSliderScroll )
END_EVENT_TABLE()

Regard3DDensificationDialogBase::Regard3DDensificationDialogBase( wxWindow* parent, wxWindowID id, const wxString& title, const wxPoint& pos, const wxSize& size, long style ) : wxDialog( parent, id, title, pos, size, style )
{
	this->SetSizeHints( wxSize( 560,-1 ), wxDefaultSize );

	wxBoxSizer* bSizer43;
	bSizer43 = new wxBoxSizer( wxVERTICAL );

	pDensificationPanel_ = new wxPanel( this, ID_DENSIFICATIONPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer44;
	bSizer44 = new wxBoxSizer( wxVERTICAL );

	wxStaticBoxSizer* pDensificationMethodSizer_;
	pDensificationMethodSizer_ = new wxStaticBoxSizer( new wxStaticBox( pDensificationPanel_, ID_DENSIFICATIONMETHODSIZER, wxT("Densification method") ), wxVERTICAL );

	pDensificationMethodChoicebook_ = new wxChoicebook( pDensificationMethodSizer_->GetStaticBox(), ID_DENSIFICATIONMETHODCHOICEBOOK, wxDefaultPosition, wxDefaultSize, wxCHB_DEFAULT );
	pR3DMVSReconParamsPanel_ = new wxPanel( pDensificationMethodChoicebook_, ID_R3DMVSRECONPARAMSPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxStaticBoxSizer* sbSizerR3DMVS;
	sbSizerR3DMVS = new wxStaticBoxSizer( new wxStaticBox( pR3DMVSReconParamsPanel_, wxID_ANY, wxT("Parameters for R3DMVS dense reconstruction") ), wxVERTICAL );

	wxFlexGridSizer* fgSizerR3DMVS;
	fgSizerR3DMVS = new wxFlexGridSizer( 5, 2, 0, 0 );
	fgSizerR3DMVS->AddGrowableCol( 1 );
	fgSizerR3DMVS->SetFlexibleDirection( wxHORIZONTAL );
	fgSizerR3DMVS->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticTextR3DMVS1 = new wxStaticText( sbSizerR3DMVS->GetStaticBox(), wxID_ANY, wxT("Quality:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextR3DMVS1->Wrap( -1 );
	fgSizerR3DMVS->Add( m_staticTextR3DMVS1, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	wxString pR3DMVSPresetChoice_Choices[] = { wxT("Fast"), wxT("Normal"), wxT("High"), wxT("Ultra") };
	int pR3DMVSPresetChoice_NChoices = sizeof( pR3DMVSPresetChoice_Choices ) / sizeof( wxString );
	pR3DMVSPresetChoice_ = new wxChoice( sbSizerR3DMVS->GetStaticBox(), ID_R3DMVSPRESETCHOICE, wxDefaultPosition, wxDefaultSize, pR3DMVSPresetChoice_NChoices, pR3DMVSPresetChoice_Choices, 0 );
	pR3DMVSPresetChoice_->SetSelection( 1 );
	pR3DMVSPresetChoice_->SetToolTip( wxT("Sets all R3DMVS parameters at once (r3dmvs dense --preset). The size of the depth maps decides detail and run time.") );

	fgSizerR3DMVS->Add( pR3DMVSPresetChoice_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	m_staticTextR3DMVS2 = new wxStaticText( sbSizerR3DMVS->GetStaticBox(), wxID_ANY, wxT("Outlier filter:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextR3DMVS2->Wrap( -1 );
	fgSizerR3DMVS->Add( m_staticTextR3DMVS2, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	wxString pR3DMVSOutlierFilterChoice_Choices[] = { wxT("Standard"), wxT("Strong"), wxT("Strongest") };
	int pR3DMVSOutlierFilterChoice_NChoices = sizeof( pR3DMVSOutlierFilterChoice_Choices ) / sizeof( wxString );
	pR3DMVSOutlierFilterChoice_ = new wxChoice( sbSizerR3DMVS->GetStaticBox(), ID_R3DMVSOUTLIERFILTERCHOICE, wxDefaultPosition, wxDefaultSize, pR3DMVSOutlierFilterChoice_NChoices, pR3DMVSOutlierFilterChoice_Choices, 0 );
	pR3DMVSOutlierFilterChoice_->SetSelection( 0 );
	pR3DMVSOutlierFilterChoice_->SetToolTip( wxT("Standard: removes unconfirmed depths and halos (the r3dmvs defaults). Strong: also removes small, mostly textureless depth segments such as sky and dark background (--weak-segment 0.001). Strongest: in addition, keeps only points seen by at least two views (--min-sources 2); a much sparser cloud (about a third of the points) with clean silhouettes.") );

	fgSizerR3DMVS->Add( pR3DMVSOutlierFilterChoice_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	m_staticTextR3DMVS4 = new wxStaticText( sbSizerR3DMVS->GetStaticBox(), wxID_ANY, wxT("Floating noise filter:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextR3DMVS4->Wrap( -1 );
	fgSizerR3DMVS->Add( m_staticTextR3DMVS4, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	wxString pR3DMVSFloatingNoiseChoice_Choices[] = { wxT("Off"), wxT("Moderate"), wxT("Strong") };
	int pR3DMVSFloatingNoiseChoice_NChoices = sizeof( pR3DMVSFloatingNoiseChoice_Choices ) / sizeof( wxString );
	pR3DMVSFloatingNoiseChoice_ = new wxChoice( sbSizerR3DMVS->GetStaticBox(), ID_R3DMVSFLOATINGNOISECHOICE, wxDefaultPosition, wxDefaultSize, pR3DMVSFloatingNoiseChoice_NChoices, pR3DMVSFloatingNoiseChoice_Choices, 0 );
	pR3DMVSFloatingNoiseChoice_->SetSelection( 0 );
	pR3DMVSFloatingNoiseChoice_->SetToolTip( wxT("Removes floating noise around the object in small or dim captures. Moderate: points on plain, textureless surfaces are kept only if more than their own image pair confirms them (--independent-texture 8). Strong: this applies to all points (--independent-support). Leaves more holes on plain surfaces such as walls and floors. Not recommended for large scenes.") );

	fgSizerR3DMVS->Add( pR3DMVSFloatingNoiseChoice_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	m_staticTextR3DMVS5 = new wxStaticText( sbSizerR3DMVS->GetStaticBox(), wxID_ANY, wxT("Surface normal filter:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextR3DMVS5->Wrap( -1 );
	fgSizerR3DMVS->Add( m_staticTextR3DMVS5, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	wxString pR3DMVSNormalAgreementChoice_Choices[] = { wxT("Off"), wxT("Moderate"), wxT("Strict") };
	int pR3DMVSNormalAgreementChoice_NChoices = sizeof( pR3DMVSNormalAgreementChoice_Choices ) / sizeof( wxString );
	pR3DMVSNormalAgreementChoice_ = new wxChoice( sbSizerR3DMVS->GetStaticBox(), ID_R3DMVSNORMALAGREEMENTCHOICE, wxDefaultPosition, wxDefaultSize, pR3DMVSNormalAgreementChoice_NChoices, pR3DMVSNormalAgreementChoice_Choices, 0 );
	pR3DMVSNormalAgreementChoice_->SetSelection( 0 );
	pR3DMVSNormalAgreementChoice_->SetToolTip( wxT("Gives smoother, cleaner surfaces, especially on small objects: depths from different images support each other only if their surfaces also face the same way. Moderate: surface normals within 30 degrees (--normal-agreement 30). Strict: within 15 degrees (--normal-agreement 15). The cloud gets sparser. Does not remove floating noise, use the floating noise filter for that.") );

	fgSizerR3DMVS->Add( pR3DMVSNormalAgreementChoice_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	m_staticTextR3DMVS3 = new wxStaticText( sbSizerR3DMVS->GetStaticBox(), wxID_ANY, wxT("Point density:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextR3DMVS3->Wrap( -1 );
	fgSizerR3DMVS->Add( m_staticTextR3DMVS3, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	wxString pR3DMVSPointDensityChoice_Choices[] = { wxT("Full"), wxT("Reduced") };
	int pR3DMVSPointDensityChoice_NChoices = sizeof( pR3DMVSPointDensityChoice_Choices ) / sizeof( wxString );
	pR3DMVSPointDensityChoice_ = new wxChoice( sbSizerR3DMVS->GetStaticBox(), ID_R3DMVSPOINTDENSITYCHOICE, wxDefaultPosition, wxDefaultSize, pR3DMVSPointDensityChoice_NChoices, pR3DMVSPointDensityChoice_Choices, 0 );
	pR3DMVSPointDensityChoice_->SetSelection( 0 );
	pR3DMVSPointDensityChoice_->SetToolTip( wxT("Full: one point per pixel footprint (--voxel-factor 1). Reduced: a sparser, cleaner looking cloud with 2.5 to 4 times fewer points (--voxel-factor 2), well suited for meshing.") );

	fgSizerR3DMVS->Add( pR3DMVSPointDensityChoice_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	sbSizerR3DMVS->Add( fgSizerR3DMVS, 0, wxEXPAND, 3 );

	pR3DMVSInfoText_ = new wxStaticText( sbSizerR3DMVS->GetStaticBox(), wxID_ANY, wxT("R3DMVS"), wxDefaultPosition, wxDefaultSize, 0 );
	pR3DMVSInfoText_->Wrap( 420 );
	sbSizerR3DMVS->Add( pR3DMVSInfoText_, 0, wxALL|wxEXPAND, 3 );


	pR3DMVSReconParamsPanel_->SetSizer( sbSizerR3DMVS );
	pR3DMVSReconParamsPanel_->Layout();
	sbSizerR3DMVS->Fit( pR3DMVSReconParamsPanel_ );
	pDensificationMethodChoicebook_->AddPage( pR3DMVSReconParamsPanel_, wxT("Dense reconstruction (R3DMVS)"), false );
	pPMVSParamsPanel_ = new wxPanel( pDensificationMethodChoicebook_, ID_PMVSPARAMSPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	pPMVSParamsBoxSizer_ = new wxStaticBoxSizer( new wxStaticBox( pPMVSParamsPanel_, ID_PMVSPARAMSBOXSIZER, wxT("Parameters for CMVS/PMVS") ), wxVERTICAL );

	wxBoxSizer* bSizer46;
	bSizer46 = new wxBoxSizer( wxHORIZONTAL );

	m_staticText29 = new wxStaticText( pPMVSParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Number of threads:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText29->Wrap( -1 );
	bSizer46->Add( m_staticText29, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxRIGHT, 3 );

	wxArrayString pNumberOfThreadsChoice_Choices;
	pNumberOfThreadsChoice_ = new wxChoice( pPMVSParamsBoxSizer_->GetStaticBox(), ID_NUMBEROFTHREADSCHOICE, wxDefaultPosition, wxDefaultSize, pNumberOfThreadsChoice_Choices, 0 );
	pNumberOfThreadsChoice_->SetSelection( 0 );
	bSizer46->Add( pNumberOfThreadsChoice_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	pPMVSParamsBoxSizer_->Add( bSizer46, 0, wxEXPAND, 5 );

	pUseCMVSCheckBox_ = new wxCheckBox( pPMVSParamsBoxSizer_->GetStaticBox(), ID_USECMVSCHECKBOX, wxT("Use visibility information (CMVS)"), wxDefaultPosition, wxDefaultSize, 0 );
	pUseCMVSCheckBox_->SetValue(true);
	pUseCMVSCheckBox_->SetToolTip( wxT("Use visibility information to speed up the computation. Recommended for large scenes.\nSwitching this off can improve densification, but is only recommended for small scenes.") );

	pPMVSParamsBoxSizer_->Add( pUseCMVSCheckBox_, 0, wxALL, 3 );

	wxBoxSizer* bSizer45;
	bSizer45 = new wxBoxSizer( wxHORIZONTAL );

	m_staticText28 = new wxStaticText( pPMVSParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Maximum number of images per cluster:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText28->Wrap( -1 );
	bSizer45->Add( m_staticText28, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pMaxImageTextCtrl_ = new wxTextCtrl( pPMVSParamsBoxSizer_->GetStaticBox(), ID_MAXIMAGETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, 0 );
	pMaxImageTextCtrl_->SetValidator( wxTextValidator( wxFILTER_NUMERIC, &maxImage_ ) );

	bSizer45->Add( pMaxImageTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	pPMVSParamsBoxSizer_->Add( bSizer45, 1, wxEXPAND, 5 );

	wxFlexGridSizer* fgSizer9;
	fgSizer9 = new wxFlexGridSizer( 5, 3, 0, 0 );
	fgSizer9->AddGrowableCol( 2 );
	fgSizer9->SetFlexibleDirection( wxHORIZONTAL );
	fgSizer9->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticText30 = new wxStaticText( pPMVSParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Level:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText30->Wrap( -1 );
	fgSizer9->Add( m_staticText30, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pPMVSLevelTextCtrl_ = new wxTextCtrl( pPMVSParamsBoxSizer_->GetStaticBox(), ID_PMVSLEVELTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer9->Add( pPMVSLevelTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pPMVSLevelSlider_ = new wxSlider( pPMVSParamsBoxSizer_->GetStaticBox(), ID_PMVSLEVELSLIDER, 1, 0, 6, wxDefaultPosition, wxSize( 400,-1 ), wxSL_AUTOTICKS|wxSL_BOTTOM|wxSL_HORIZONTAL );
	fgSizer9->Add( pPMVSLevelSlider_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText31 = new wxStaticText( pPMVSParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Cell size:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText31->Wrap( -1 );
	fgSizer9->Add( m_staticText31, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pPMVSCellSizeTextCtrl_ = new wxTextCtrl( pPMVSParamsBoxSizer_->GetStaticBox(), ID_PMVSCELLSIZETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer9->Add( pPMVSCellSizeTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pPMVSCellSizeSlider_ = new wxSlider( pPMVSParamsBoxSizer_->GetStaticBox(), ID_PMVSCELLSIZESLIDER, 2, 1, 7, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_BOTTOM|wxSL_HORIZONTAL );
	fgSizer9->Add( pPMVSCellSizeSlider_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText32 = new wxStaticText( pPMVSParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Threshold:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText32->Wrap( -1 );
	fgSizer9->Add( m_staticText32, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pPMVSThresholdTextCtrl_ = new wxTextCtrl( pPMVSParamsBoxSizer_->GetStaticBox(), ID_PMVSTHRESHOLDTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer9->Add( pPMVSThresholdTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pPMVSThresholdSlider_ = new wxSlider( pPMVSParamsBoxSizer_->GetStaticBox(), ID_PMVSTHRESHOLDSLIDER, 70, 0, 100, wxDefaultPosition, wxDefaultSize, wxSL_HORIZONTAL );
	fgSizer9->Add( pPMVSThresholdSlider_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText33 = new wxStaticText( pPMVSParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("wsize:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText33->Wrap( -1 );
	fgSizer9->Add( m_staticText33, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pPMVSWSizeTextCtrl_ = new wxTextCtrl( pPMVSParamsBoxSizer_->GetStaticBox(), ID_PMVSWSIZETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer9->Add( pPMVSWSizeTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pPMVSWSizeSlider_ = new wxSlider( pPMVSParamsBoxSizer_->GetStaticBox(), ID_PMVSWSIZESLIDER, 7, 5, 20, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_HORIZONTAL );
	fgSizer9->Add( pPMVSWSizeSlider_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText34 = new wxStaticText( pPMVSParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Min. image num:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText34->Wrap( -1 );
	fgSizer9->Add( m_staticText34, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pPMVSMinImageNumTextCtrl_ = new wxTextCtrl( pPMVSParamsBoxSizer_->GetStaticBox(), ID_PMVSMINIMAGENUMTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer9->Add( pPMVSMinImageNumTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pPMVSMinImageNumSlider_ = new wxSlider( pPMVSParamsBoxSizer_->GetStaticBox(), ID_PMVSMINIMAGENUMSLIDER, 3, 2, 6, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_HORIZONTAL );
	fgSizer9->Add( pPMVSMinImageNumSlider_, 1, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );


	pPMVSParamsBoxSizer_->Add( fgSizer9, 0, wxEXPAND, 3 );


	pPMVSParamsPanel_->SetSizer( pPMVSParamsBoxSizer_ );
	pPMVSParamsPanel_->Layout();
	pPMVSParamsBoxSizer_->Fit( pPMVSParamsPanel_ );
	pDensificationMethodChoicebook_->AddPage( pPMVSParamsPanel_, wxT("CMVS/PMVS"), false );
	pDMReconParamsPanel_ = new wxPanel( pDensificationMethodChoicebook_, ID_DMRECONPARAMSPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	pMVEParamsBoxSizer_ = new wxStaticBoxSizer( new wxStaticBox( pDMReconParamsPanel_, ID_MVEPARAMSBOXSIZER, wxT("Multi-View Environment") ), wxVERTICAL );

	wxFlexGridSizer* fgSizer14;
	fgSizer14 = new wxFlexGridSizer( 2, 3, 0, 0 );
	fgSizer14->AddGrowableCol( 2 );
	fgSizer14->SetFlexibleDirection( wxHORIZONTAL );
	fgSizer14->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticText53 = new wxStaticText( pMVEParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Scale:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText53->Wrap( -1 );
	fgSizer14->Add( m_staticText53, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pMVEScaleTextCtrl_ = new wxTextCtrl( pMVEParamsBoxSizer_->GetStaticBox(), ID_MVESCALETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer14->Add( pMVEScaleTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pMVEScaleSlider_ = new wxSlider( pMVEParamsBoxSizer_->GetStaticBox(), ID_MVESCALESLIDER, 2, 0, 6, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_HORIZONTAL );
	pMVEScaleSlider_->SetToolTip( wxT("Reconstruction on given scale. Smaller scale will increase detail, but also will take more time to compute.\nScale 0 is not recommended.") );

	fgSizer14->Add( pMVEScaleSlider_, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText54 = new wxStaticText( pMVEParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Filter width:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText54->Wrap( -1 );
	fgSizer14->Add( m_staticText54, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pMVEFilterWidthTextCtrl_ = new wxTextCtrl( pMVEParamsBoxSizer_->GetStaticBox(), ID_MVEFILTERWIDTHTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer14->Add( pMVEFilterWidthTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pMVEFilterWidthSlider_ = new wxSlider( pMVEParamsBoxSizer_->GetStaticBox(), ID_MVEFILTERWIDTHSLIDER, 2, 1, 5, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_HORIZONTAL );
	pMVEFilterWidthSlider_->SetToolTip( wxT("Patch size for NCC based comparison.\nHigher values produce better results but take longer to compute.") );

	fgSizer14->Add( pMVEFilterWidthSlider_, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );


	pMVEParamsBoxSizer_->Add( fgSizer14, 1, wxEXPAND, 3 );


	pDMReconParamsPanel_->SetSizer( pMVEParamsBoxSizer_ );
	pDMReconParamsPanel_->Layout();
	pMVEParamsBoxSizer_->Fit( pDMReconParamsPanel_ );
	pDensificationMethodChoicebook_->AddPage( pDMReconParamsPanel_, wxT("Multi-View Environment (MVE)"), false );
	pSMVSReconParamsPanel_ = new wxPanel( pDensificationMethodChoicebook_, ID_SMVSRECONPARAMSPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxStaticBoxSizer* sbSizer26;
	sbSizer26 = new wxStaticBoxSizer( new wxStaticBox( pSMVSReconParamsPanel_, wxID_ANY, wxT("Parameters for Shading-Aware Multi-view Stereo") ), wxVERTICAL );

	wxFlexGridSizer* fgSizer16;
	fgSizer16 = new wxFlexGridSizer( 5, 3, 0, 0 );
	fgSizer16->AddGrowableCol( 2 );
	fgSizer16->SetFlexibleDirection( wxHORIZONTAL );
	fgSizer16->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticText57 = new wxStaticText( sbSizer26->GetStaticBox(), wxID_ANY, wxT("Scale input images:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText57->Wrap( -1 );
	fgSizer16->Add( m_staticText57, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pSMVSInputScaleTextCtrl_ = new wxTextCtrl( sbSizer26->GetStaticBox(), ID_SMVSINPUTSCALETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer16->Add( pSMVSInputScaleTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pSMVSInputScaleSlider_ = new wxSlider( sbSizer26->GetStaticBox(), ID_SMVSINPUTSCALESLIDER, 1, 0, 6, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_HORIZONTAL );
	pSMVSInputScaleSlider_->SetToolTip( wxT("This parameter affects the size of the input images and will downscale them by the respective power of 2 (e.g. 2 would downscale to 1/4th of the original size)") );

	fgSizer16->Add( pSMVSInputScaleSlider_, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText58 = new wxStaticText( sbSizer26->GetStaticBox(), wxID_ANY, wxT("Scale of output depth:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText58->Wrap( -1 );
	fgSizer16->Add( m_staticText58, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pSMVSOutputScaleTextCtrl_ = new wxTextCtrl( sbSizer26->GetStaticBox(), ID_SMVSOUTPUTSCALETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer16->Add( pSMVSOutputScaleTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pSMVSOutputScaleSlider_ = new wxSlider( sbSizer26->GetStaticBox(), ID_SMVSOUTPUTSCALESLIDER, 2, 0, 6, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_HORIZONTAL );
	pSMVSOutputScaleSlider_->SetToolTip( wxT("This parameter affects the scale of the optimization - the finest resolution of the bicubic patches will have the size of the respective power of 2 (e.g. 2 will optimize patches covering down to 4x4 pixels)") );

	fgSizer16->Add( pSMVSOutputScaleSlider_, 0, wxALL|wxEXPAND, 3 );

	m_staticText59 = new wxStaticText( sbSizer26->GetStaticBox(), wxID_ANY, wxT("Shading-based optimization:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText59->Wrap( -1 );
	fgSizer16->Add( m_staticText59, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pSMVSShadingOptCheckBox_ = new wxCheckBox( sbSizer26->GetStaticBox(), ID_SMVSSHADINGOPTCHECKBOX, wxEmptyString, wxDefaultPosition, wxDefaultSize, 0 );
	pSMVSShadingOptCheckBox_->SetToolTip( wxT("Switch on the shading-based optimization. Keep in mind that the lighting model is limited to a low-dimensional global illumination based in spherical harmonics. This model cannot handle complex scenes. ") );

	fgSizer16->Add( pSMVSShadingOptCheckBox_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	fgSizer16->Add( 0, 0, 1, wxEXPAND, 5 );

	m_staticText60 = new wxStaticText( sbSizer26->GetStaticBox(), wxID_ANY, wxT("Semi-global matching:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText60->Wrap( -1 );
	fgSizer16->Add( m_staticText60, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pSMVSSemiGlobalMatcihingCheckBox_ = new wxCheckBox( sbSizer26->GetStaticBox(), ID_SMVSSEMIGLOBALMATCIHINGCHECKBOX, wxEmptyString, wxDefaultPosition, wxDefaultSize, 0 );
	pSMVSSemiGlobalMatcihingCheckBox_->SetValue(true);
	pSMVSSemiGlobalMatcihingCheckBox_->SetToolTip( wxT("The basic algorithms rely on a sparse initialization and surface expansion / shrinking to generate a good coverage of the scene. This is not guaranteed to work reliably for every scene. This application also contains an extension that initializes the surface with a coarse SGM to increase coverage.") );

	fgSizer16->Add( pSMVSSemiGlobalMatcihingCheckBox_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	fgSizer16->Add( 0, 0, 1, wxEXPAND, 5 );

	m_staticText61 = new wxStaticText( sbSizer26->GetStaticBox(), wxID_ANY, wxT("Surface smoothing factor:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText61->Wrap( -1 );
	fgSizer16->Add( m_staticText61, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pSMVSSurfaceSmoothingFactorTextCtrl_ = new wxTextCtrl( sbSizer26->GetStaticBox(), ID_SMVSSURFACESMOOTHINGFACTORTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer16->Add( pSMVSSurfaceSmoothingFactorTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pSMVSSurfaceSmoothingFactorSlider_ = new wxSlider( sbSizer26->GetStaticBox(), ID_SMVSSURFACESMOOTHINGFACTORSLIDER, 10, 0, 100, wxDefaultPosition, wxDefaultSize, wxSL_HORIZONTAL );
	pSMVSSurfaceSmoothingFactorSlider_->SetToolTip( wxT("Regularization parameter, a higher alpha leads to smoother surfaces") );

	fgSizer16->Add( pSMVSSurfaceSmoothingFactorSlider_, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );


	sbSizer26->Add( fgSizer16, 1, wxEXPAND, 3 );


	pSMVSReconParamsPanel_->SetSizer( sbSizer26 );
	pSMVSReconParamsPanel_->Layout();
	sbSizer26->Fit( pSMVSReconParamsPanel_ );
	pDensificationMethodChoicebook_->AddPage( pSMVSReconParamsPanel_, wxT("Shading-Aware Multi-view Stereo (SMVS)"), false );
	pColmapReconParamsPanel_ = new wxPanel( pDensificationMethodChoicebook_, ID_COLMAPRECONPARAMSPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxStaticBoxSizer* sbSizerColmap;
	sbSizerColmap = new wxStaticBoxSizer( new wxStaticBox( pColmapReconParamsPanel_, wxID_ANY, wxT("Parameters for COLMAP dense reconstruction") ), wxVERTICAL );

	wxFlexGridSizer* fgSizerColmap;
	fgSizerColmap = new wxFlexGridSizer( 6, 3, 0, 0 );
	fgSizerColmap->AddGrowableCol( 2 );
	fgSizerColmap->SetFlexibleDirection( wxHORIZONTAL );
	fgSizerColmap->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticTextColmap1 = new wxStaticText( sbSizerColmap->GetStaticBox(), wxID_ANY, wxT("Max image size:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextColmap1->Wrap( -1 );
	fgSizerColmap->Add( m_staticTextColmap1, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pColmapMaxImageSizeTextCtrl_ = new wxTextCtrl( sbSizerColmap->GetStaticBox(), ID_COLMAPMAXIMAGESIZETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizerColmap->Add( pColmapMaxImageSizeTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pColmapMaxImageSizeSlider_ = new wxSlider( sbSizerColmap->GetStaticBox(), ID_COLMAPMAXIMAGESIZESLIDER, 0, 0, 5, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_HORIZONTAL );
	pColmapMaxImageSizeSlider_->SetToolTip( wxT("Limits the resolution used for undistortion and stereo matching (image_undistorter / PatchMatchStereo max_image_size). Original is slowest but most detailed; smaller sizes are much faster.") );

	fgSizerColmap->Add( pColmapMaxImageSizeSlider_, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticTextColmap2 = new wxStaticText( sbSizerColmap->GetStaticBox(), wxID_ANY, wxT("Window radius:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextColmap2->Wrap( -1 );
	fgSizerColmap->Add( m_staticTextColmap2, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pColmapWindowRadiusTextCtrl_ = new wxTextCtrl( sbSizerColmap->GetStaticBox(), ID_COLMAPWINDOWRADIUSTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizerColmap->Add( pColmapWindowRadiusTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pColmapWindowRadiusSlider_ = new wxSlider( sbSizerColmap->GetStaticBox(), ID_COLMAPWINDOWRADIUSSLIDER, 5, 1, 9, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_HORIZONTAL );
	pColmapWindowRadiusSlider_->SetToolTip( wxT("Radius (pixels) of the patch window used for photometric matching (PatchMatchStereo window_radius). Larger windows are more robust to noise but slower and can over-smooth fine detail.") );

	fgSizerColmap->Add( pColmapWindowRadiusSlider_, 0, wxALL|wxEXPAND, 3 );

	m_staticTextColmap3 = new wxStaticText( sbSizerColmap->GetStaticBox(), wxID_ANY, wxT("Geometric consistency:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextColmap3->Wrap( -1 );
	fgSizerColmap->Add( m_staticTextColmap3, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pColmapGeomConsistencyCheckBox_ = new wxCheckBox( sbSizerColmap->GetStaticBox(), ID_COLMAPGEOMCONSISTENCYCHECKBOX, wxEmptyString, wxDefaultPosition, wxDefaultSize, 0 );
	pColmapGeomConsistencyCheckBox_->SetValue(true);
	pColmapGeomConsistencyCheckBox_->SetToolTip( wxT("Enable the geometric consistency term during stereo matching (PatchMatchStereo geom_consistency). Slower but noticeably more accurate; recommended.") );

	fgSizerColmap->Add( pColmapGeomConsistencyCheckBox_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	fgSizerColmap->Add( 0, 0, 1, wxEXPAND, 5 );

	m_staticTextColmap4 = new wxStaticText( sbSizerColmap->GetStaticBox(), wxID_ANY, wxT("Filter outliers:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextColmap4->Wrap( -1 );
	fgSizerColmap->Add( m_staticTextColmap4, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pColmapFilterCheckBox_ = new wxCheckBox( sbSizerColmap->GetStaticBox(), ID_COLMAPFILTERCHECKBOX, wxEmptyString, wxDefaultPosition, wxDefaultSize, 0 );
	pColmapFilterCheckBox_->SetValue(true);
	pColmapFilterCheckBox_->SetToolTip( wxT("Remove low-confidence depth/normal estimates before fusion (PatchMatchStereo filter). Turning this off keeps more points but adds more noise.") );

	fgSizerColmap->Add( pColmapFilterCheckBox_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	fgSizerColmap->Add( 0, 0, 1, wxEXPAND, 5 );

	m_staticTextColmap5 = new wxStaticText( sbSizerColmap->GetStaticBox(), wxID_ANY, wxT("Max reprojection error:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextColmap5->Wrap( -1 );
	fgSizerColmap->Add( m_staticTextColmap5, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pColmapMaxReprojErrorTextCtrl_ = new wxTextCtrl( sbSizerColmap->GetStaticBox(), ID_COLMAPMAXREPROJERRORTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizerColmap->Add( pColmapMaxReprojErrorTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pColmapMaxReprojErrorSlider_ = new wxSlider( sbSizerColmap->GetStaticBox(), ID_COLMAPMAXREPROJERRORSLIDER, 20, 1, 50, wxDefaultPosition, wxDefaultSize, wxSL_HORIZONTAL );
	pColmapMaxReprojErrorSlider_->SetToolTip( wxT("Maximum reprojection error, in pixels, allowed when fusing depth maps into the point cloud (StereoFusion max_reproj_error). Lower values give a cleaner but sparser cloud.") );

	fgSizerColmap->Add( pColmapMaxReprojErrorSlider_, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticTextColmap6 = new wxStaticText( sbSizerColmap->GetStaticBox(), wxID_ANY, wxT("Use CUDA (GPU):"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextColmap6->Wrap( -1 );
	fgSizerColmap->Add( m_staticTextColmap6, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pColmapUseCudaCheckBox_ = new wxCheckBox( sbSizerColmap->GetStaticBox(), ID_COLMAPUSECUDACHECKBOX, wxEmptyString, wxDefaultPosition, wxDefaultSize, 0 );
	pColmapUseCudaCheckBox_->SetValue(true);
	pColmapUseCudaCheckBox_->SetToolTip( wxT("Whether an NVIDIA/CUDA GPU and the CUDA build of COLMAP were detected (read-only). COLMAP's dense reconstruction has no CPU fallback, so this must be checked for COLMAP densification to work; if it isn't, use a different densification method.") );

	fgSizerColmap->Add( pColmapUseCudaCheckBox_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	fgSizerColmap->Add( 0, 0, 1, wxEXPAND, 5 );


	sbSizerColmap->Add( fgSizerColmap, 1, wxEXPAND, 3 );


	pColmapReconParamsPanel_->SetSizer( sbSizerColmap );
	pColmapReconParamsPanel_->Layout();
	sbSizerColmap->Fit( pColmapReconParamsPanel_ );
	pDensificationMethodChoicebook_->AddPage( pColmapReconParamsPanel_, wxT("Dense reconstruction (COLMAP)"), false );
	pOpenMVSReconParamsPanel_ = new wxPanel( pDensificationMethodChoicebook_, ID_OPENMVSRECONPARAMSPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxStaticBoxSizer* sbSizerOpenMVS;
	sbSizerOpenMVS = new wxStaticBoxSizer( new wxStaticBox( pOpenMVSReconParamsPanel_, wxID_ANY, wxT("Parameters for OpenMVS dense reconstruction") ), wxVERTICAL );

	wxFlexGridSizer* fgSizerOpenMVS;
	fgSizerOpenMVS = new wxFlexGridSizer( 3, 3, 0, 0 );
	fgSizerOpenMVS->AddGrowableCol( 2 );
	fgSizerOpenMVS->SetFlexibleDirection( wxHORIZONTAL );
	fgSizerOpenMVS->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticTextOpenMVS1 = new wxStaticText( sbSizerOpenMVS->GetStaticBox(), wxID_ANY, wxT("Resolution level:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOpenMVS1->Wrap( -1 );
	fgSizerOpenMVS->Add( m_staticTextOpenMVS1, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pOpenMVSResolutionLevelTextCtrl_ = new wxTextCtrl( sbSizerOpenMVS->GetStaticBox(), ID_OPENMVSRESOLUTIONLEVELTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizerOpenMVS->Add( pOpenMVSResolutionLevelTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pOpenMVSResolutionLevelSlider_ = new wxSlider( sbSizerOpenMVS->GetStaticBox(), ID_OPENMVSRESOLUTIONLEVELSLIDER, 1, 0, 4, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_HORIZONTAL );
	pOpenMVSResolutionLevelSlider_->SetToolTip( wxT("How many times the images are halved before depth maps are computed (DensifyPointCloud --resolution-level). 0 uses the full resolution: most detailed, but slowest.") );

	fgSizerOpenMVS->Add( pOpenMVSResolutionLevelSlider_, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticTextOpenMVS2 = new wxStaticText( sbSizerOpenMVS->GetStaticBox(), wxID_ANY, wxT("Number of views:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOpenMVS2->Wrap( -1 );
	fgSizerOpenMVS->Add( m_staticTextOpenMVS2, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pOpenMVSNumberViewsTextCtrl_ = new wxTextCtrl( sbSizerOpenMVS->GetStaticBox(), ID_OPENMVSNUMBERVIEWSTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizerOpenMVS->Add( pOpenMVSNumberViewsTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pOpenMVSNumberViewsSlider_ = new wxSlider( sbSizerOpenMVS->GetStaticBox(), ID_OPENMVSNUMBERVIEWSSLIDER, 5, 0, 12, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_HORIZONTAL );
	pOpenMVSNumberViewsSlider_->SetToolTip( wxT("Number of neighbor views used to estimate each depth map (--number-views). 0 uses all available neighbor views.") );

	fgSizerOpenMVS->Add( pOpenMVSNumberViewsSlider_, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticTextOpenMVS3 = new wxStaticText( sbSizerOpenMVS->GetStaticBox(), wxID_ANY, wxT("Min. views for fusion:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOpenMVS3->Wrap( -1 );
	fgSizerOpenMVS->Add( m_staticTextOpenMVS3, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pOpenMVSNumberViewsFuseTextCtrl_ = new wxTextCtrl( sbSizerOpenMVS->GetStaticBox(), ID_OPENMVSNUMBERVIEWSFUSETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizerOpenMVS->Add( pOpenMVSNumberViewsFuseTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pOpenMVSNumberViewsFuseSlider_ = new wxSlider( sbSizerOpenMVS->GetStaticBox(), ID_OPENMVSNUMBERVIEWSFUSESLIDER, 2, 1, 8, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_HORIZONTAL );
	pOpenMVSNumberViewsFuseSlider_->SetToolTip( wxT("Minimum number of images that have to agree on a depth estimate for it to be kept during fusion (--number-views-fuse). Higher values give fewer, but more reliable points.") );

	fgSizerOpenMVS->Add( pOpenMVSNumberViewsFuseSlider_, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );


	sbSizerOpenMVS->Add( fgSizerOpenMVS, 1, wxEXPAND, 3 );


	pOpenMVSReconParamsPanel_->SetSizer( sbSizerOpenMVS );
	pOpenMVSReconParamsPanel_->Layout();
	sbSizerOpenMVS->Fit( pOpenMVSReconParamsPanel_ );
	pDensificationMethodChoicebook_->AddPage( pOpenMVSReconParamsPanel_, wxT("Dense reconstruction (OpenMVS)"), false );
	pDensificationMethodSizer_->Add( pDensificationMethodChoicebook_, 1, wxEXPAND | wxALL, 3 );


	bSizer44->Add( pDensificationMethodSizer_, 1, wxEXPAND, 3 );


	bSizer44->Add( 0, 20, 0, wxEXPAND, 5 );

	pStdDialogButtonSizer_ = new wxStdDialogButtonSizer();
	pStdDialogButtonSizer_OK = new wxButton( pDensificationPanel_, wxID_OK );
	pStdDialogButtonSizer_->AddButton( pStdDialogButtonSizer_OK );
	pStdDialogButtonSizer_Cancel = new wxButton( pDensificationPanel_, wxID_CANCEL );
	pStdDialogButtonSizer_->AddButton( pStdDialogButtonSizer_Cancel );
	pStdDialogButtonSizer_->Realize();

	bSizer44->Add( pStdDialogButtonSizer_, 0, wxALL|wxEXPAND, 3 );


	pDensificationPanel_->SetSizer( bSizer44 );
	pDensificationPanel_->Layout();
	bSizer44->Fit( pDensificationPanel_ );
	bSizer43->Add( pDensificationPanel_, 1, wxEXPAND, 3 );


	this->SetSizer( bSizer43 );
	this->Layout();
	bSizer43->Fit( this );

	this->Centre( wxBOTH );
}

Regard3DDensificationDialogBase::~Regard3DDensificationDialogBase()
{
}

BEGIN_EVENT_TABLE( Regard3DSurfaceDialogBase, wxDialog )
	EVT_INIT_DIALOG( Regard3DSurfaceDialogBase::_wxFB_OnInitDialog )
	EVT_RADIOBOX( ID_SURFACEGENERATIONMETHODRADIOBOX, Regard3DSurfaceDialogBase::_wxFB_OnSurfaceGenerationMethodRadioBox )
	EVT_COMMAND_SCROLL( ID_POISSONDEPTHSLIDER, Regard3DSurfaceDialogBase::_wxFB_OnPoissonDepthSliderScroll )
	EVT_COMMAND_SCROLL( ID_POISSONSAMPLESPERNODESLIDER, Regard3DSurfaceDialogBase::_wxFB_OnPoissonSamplesPerNodeSliderScroll )
	EVT_COMMAND_SCROLL( ID_POISSONPOINTWEIGHTSLIDER, Regard3DSurfaceDialogBase::_wxFB_OnPoissonPointWeightSliderScroll )
	EVT_COMMAND_SCROLL( ID_POISSONTRIMTHRESHOLDSLIDER, Regard3DSurfaceDialogBase::_wxFB_OnPoissonTrimThresholdSliderScroll )
	EVT_COMMAND_SCROLL( ID_FSSRREFINEOCTREELEVELSSLIDER, Regard3DSurfaceDialogBase::_wxFB_OnFSSRRefineOctreeLevelsSliderScroll )
	EVT_COMMAND_SCROLL( ID_FSSRSCALEFACTORMULTIPLIERSLIDER, Regard3DSurfaceDialogBase::_wxFB_OnFSSRScaleFactorMultiplierSliderScroll )
	EVT_COMMAND_SCROLL( ID_FSSRCONFIDENCETHRESHOLDSLIDER, Regard3DSurfaceDialogBase::_wxFB_OnFSSRConfidenceThresholdSliderScroll )
	EVT_COMMAND_SCROLL( ID_FSSRMINCOMPONENTSIZESLIDER, Regard3DSurfaceDialogBase::_wxFB_OnFSSRMinComponentSizeSliderScroll )
	EVT_COMMAND_SCROLL( ID_OPENMVSMINPOINTDISTANCESLIDER, Regard3DSurfaceDialogBase::_wxFB_OnOpenMVSMinPointDistanceSliderScroll )
	EVT_COMMAND_SCROLL( ID_OPENMVSSMOOTHITERATIONSSLIDER, Regard3DSurfaceDialogBase::_wxFB_OnOpenMVSSmoothIterationsSliderScroll )
	EVT_RADIOBOX( ID_PCOLORIZATIONMETHODRADIOBOX_, Regard3DSurfaceDialogBase::_wxFB_OnColorizationMethodRadioBox )
	EVT_COMMAND_SCROLL( ID_COLVERTNUMBEROFNEIGHBOURSSLIDER, Regard3DSurfaceDialogBase::_wxFB_OnColVertNumberOfNeighboursSliderScroll )
END_EVENT_TABLE()

Regard3DSurfaceDialogBase::Regard3DSurfaceDialogBase( wxWindow* parent, wxWindowID id, const wxString& title, const wxPoint& pos, const wxSize& size, long style ) : wxDialog( parent, id, title, pos, size, style )
{
	this->SetSizeHints( wxSize( 600,-1 ), wxDefaultSize );

	wxBoxSizer* bSizer48;
	bSizer48 = new wxBoxSizer( wxVERTICAL );

	pSurfacePanel_ = new wxPanel( this, ID_SURFACEPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer49;
	bSizer49 = new wxBoxSizer( wxVERTICAL );

	pSurfaceScrolledWindow_ = new wxScrolledWindow( pSurfacePanel_, ID_SURFACESCROLLEDWINDOW, wxDefaultPosition, wxDefaultSize, wxVSCROLL );
	pSurfaceScrolledWindow_->SetScrollRate( 0, 10 );
	wxBoxSizer* bSizerSurfaceContent;
	bSizerSurfaceContent = new wxBoxSizer( wxVERTICAL );

	wxString pSurfaceGenerationMethodRadioBox_Choices[] = { wxT("Poisson surface reconstruction"), wxT("Floating scale surface reconstruction"), wxT("OpenMVS mesh reconstruction") };
	int pSurfaceGenerationMethodRadioBox_NChoices = sizeof( pSurfaceGenerationMethodRadioBox_Choices ) / sizeof( wxString );
	pSurfaceGenerationMethodRadioBox_ = new wxRadioBox( pSurfaceScrolledWindow_, ID_SURFACEGENERATIONMETHODRADIOBOX, wxT("Surface generation method"), wxDefaultPosition, wxDefaultSize, pSurfaceGenerationMethodRadioBox_NChoices, pSurfaceGenerationMethodRadioBox_Choices, 3, wxRA_SPECIFY_COLS );
	pSurfaceGenerationMethodRadioBox_->SetSelection( 0 );
	bSizerSurfaceContent->Add( pSurfaceGenerationMethodRadioBox_, 0, wxALL, 3 );

	pPoissonParamsBoxSizer_ = new wxStaticBoxSizer( new wxStaticBox( pSurfaceScrolledWindow_, ID_POISSONPARAMSBOXSIZER, wxT("Poisson surface reconstruction parameters") ), wxVERTICAL );

	wxFlexGridSizer* fgSizer11;
	fgSizer11 = new wxFlexGridSizer( 4, 3, 0, 0 );
	fgSizer11->AddGrowableCol( 2 );
	fgSizer11->SetFlexibleDirection( wxHORIZONTAL );
	fgSizer11->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticText39 = new wxStaticText( pPoissonParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Depth:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText39->Wrap( -1 );
	fgSizer11->Add( m_staticText39, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pPoissonDepthTextCtrl_ = new wxTextCtrl( pPoissonParamsBoxSizer_->GetStaticBox(), ID_POISSONDEPTHTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer11->Add( pPoissonDepthTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pPoissonDepthSlider_ = new wxSlider( pPoissonParamsBoxSizer_->GetStaticBox(), ID_POISSONDEPTHSLIDER, 9, 6, 20, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_HORIZONTAL );
	pPoissonDepthSlider_->SetMinSize( wxSize( 300,-1 ) );

	fgSizer11->Add( pPoissonDepthSlider_, 1, wxALL|wxEXPAND, 3 );

	m_staticText52 = new wxStaticText( pPoissonParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Samples per node:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText52->Wrap( -1 );
	fgSizer11->Add( m_staticText52, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pPoissonSamplesPerNodeTextCtrl_ = new wxTextCtrl( pPoissonParamsBoxSizer_->GetStaticBox(), ID_POISSONSAMPLESPERNODETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer11->Add( pPoissonSamplesPerNodeTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pPoissonSamplesPerNodeSlider_ = new wxSlider( pPoissonParamsBoxSizer_->GetStaticBox(), ID_POISSONSAMPLESPERNODESLIDER, 10, 10, 200, wxDefaultPosition, wxDefaultSize, wxSL_HORIZONTAL );
	fgSizer11->Add( pPoissonSamplesPerNodeSlider_, 1, wxALL|wxEXPAND, 3 );

	m_staticText40 = new wxStaticText( pPoissonParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Point weight:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText40->Wrap( -1 );
	fgSizer11->Add( m_staticText40, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pPoissonPointWeightTextCtrl_ = new wxTextCtrl( pPoissonParamsBoxSizer_->GetStaticBox(), ID_POISSONPOINTWEIGHTTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer11->Add( pPoissonPointWeightTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pPoissonPointWeightSlider_ = new wxSlider( pPoissonParamsBoxSizer_->GetStaticBox(), ID_POISSONPOINTWEIGHTSLIDER, 40, 0, 100, wxDefaultPosition, wxDefaultSize, wxSL_HORIZONTAL );
	fgSizer11->Add( pPoissonPointWeightSlider_, 1, wxALL|wxEXPAND, 3 );

	m_staticText41 = new wxStaticText( pPoissonParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Trim threshold:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText41->Wrap( -1 );
	fgSizer11->Add( m_staticText41, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pPoissonTrimThresholdTextCtrl_ = new wxTextCtrl( pPoissonParamsBoxSizer_->GetStaticBox(), ID_POISSONTRIMTHRESHOLDTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer11->Add( pPoissonTrimThresholdTextCtrl_, 1, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pPoissonTrimThresholdSlider_ = new wxSlider( pPoissonParamsBoxSizer_->GetStaticBox(), ID_POISSONTRIMTHRESHOLDSLIDER, 50, 0, 100, wxDefaultPosition, wxDefaultSize, wxSL_HORIZONTAL );
	fgSizer11->Add( pPoissonTrimThresholdSlider_, 1, wxALL|wxEXPAND, 3 );


	pPoissonParamsBoxSizer_->Add( fgSizer11, 0, wxEXPAND, 5 );


	bSizerSurfaceContent->Add( pPoissonParamsBoxSizer_, 0, wxALL|wxEXPAND, 3 );

	pFSSRParamsBoxSizer_ = new wxStaticBoxSizer( new wxStaticBox( pSurfaceScrolledWindow_, ID_FSSRPARAMSBOXSIZER, wxT("Floating scale surface reconstruction parameters") ), wxVERTICAL );

	wxFlexGridSizer* fgSizer15;
	fgSizer15 = new wxFlexGridSizer( 4, 3, 0, 0 );
	fgSizer15->AddGrowableCol( 2 );
	fgSizer15->SetFlexibleDirection( wxHORIZONTAL );
	fgSizer15->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticText55 = new wxStaticText( pFSSRParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Levels:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText55->Wrap( -1 );
	fgSizer15->Add( m_staticText55, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pFSSRRefineOctreeLevelsTextCtrl_ = new wxTextCtrl( pFSSRParamsBoxSizer_->GetStaticBox(), ID_FSSRREFINEOCTREELEVELSTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer15->Add( pFSSRRefineOctreeLevelsTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pFSSRRefineOctreeLevelsSlider_ = new wxSlider( pFSSRParamsBoxSizer_->GetStaticBox(), ID_FSSRREFINEOCTREELEVELSSLIDER, 0, 0, 5, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_HORIZONTAL );
	pFSSRRefineOctreeLevelsSlider_->SetToolTip( wxT("Refines octree with N levels.\nHigher values produce finer meshes but take longer to compute.") );

	fgSizer15->Add( pFSSRRefineOctreeLevelsSlider_, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText56 = new wxStaticText( pFSSRParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Scale factor multiplier:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText56->Wrap( -1 );
	fgSizer15->Add( m_staticText56, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pFSSRScaleFactorMultiplierTextCtrl_ = new wxTextCtrl( pFSSRParamsBoxSizer_->GetStaticBox(), ID_FSSRSCALEFACTORMULTIPLIERTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer15->Add( pFSSRScaleFactorMultiplierTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pFSSRScaleFactorMultiplierSlider_ = new wxSlider( pFSSRParamsBoxSizer_->GetStaticBox(), ID_FSSRSCALEFACTORMULTIPLIERSLIDER, 5, 0, 95, wxDefaultPosition, wxDefaultSize, wxSL_HORIZONTAL );
	fgSizer15->Add( pFSSRScaleFactorMultiplierSlider_, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText57 = new wxStaticText( pFSSRParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Confidence threshold:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText57->Wrap( -1 );
	fgSizer15->Add( m_staticText57, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pFSSRConfidenceThresholdTextCtrl_ = new wxTextCtrl( pFSSRParamsBoxSizer_->GetStaticBox(), ID_FSSRCONFIDENCETHRESHOLDTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer15->Add( pFSSRConfidenceThresholdTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pFSSRConfidenceThresholdSlider_ = new wxSlider( pFSSRParamsBoxSizer_->GetStaticBox(), ID_FSSRCONFIDENCETHRESHOLDSLIDER, 10, 10, 200, wxDefaultPosition, wxDefaultSize, wxSL_HORIZONTAL );
	fgSizer15->Add( pFSSRConfidenceThresholdSlider_, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticText58 = new wxStaticText( pFSSRParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Min. component size:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText58->Wrap( -1 );
	fgSizer15->Add( m_staticText58, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pFSSRMinComponentSizeTextCtrl_ = new wxTextCtrl( pFSSRParamsBoxSizer_->GetStaticBox(), ID_FSSRMINCOMPONENTSIZETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizer15->Add( pFSSRMinComponentSizeTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pFSSRMinComponentSizeSlider_ = new wxSlider( pFSSRParamsBoxSizer_->GetStaticBox(), ID_FSSRMINCOMPONENTSIZESLIDER, 16, 0, 100, wxDefaultPosition, wxDefaultSize, wxSL_HORIZONTAL );
	fgSizer15->Add( pFSSRMinComponentSizeSlider_, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );


	pFSSRParamsBoxSizer_->Add( fgSizer15, 1, wxEXPAND, 3 );


	bSizerSurfaceContent->Add( pFSSRParamsBoxSizer_, 0, wxALL|wxEXPAND, 3 );

	pOpenMVSParamsBoxSizer_ = new wxStaticBoxSizer( new wxStaticBox( pSurfaceScrolledWindow_, ID_OPENMVSPARAMSBOXSIZER, wxT("OpenMVS mesh reconstruction parameters") ), wxVERTICAL );

	wxFlexGridSizer* fgSizerOpenMVSSurface;
	fgSizerOpenMVSSurface = new wxFlexGridSizer( 3, 3, 0, 0 );
	fgSizerOpenMVSSurface->AddGrowableCol( 2 );
	fgSizerOpenMVSSurface->SetFlexibleDirection( wxHORIZONTAL );
	fgSizerOpenMVSSurface->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticTextOpenMVSSurf1 = new wxStaticText( pOpenMVSParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Min. point distance:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOpenMVSSurf1->Wrap( -1 );
	fgSizerOpenMVSSurface->Add( m_staticTextOpenMVSSurf1, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pOpenMVSMinPointDistanceTextCtrl_ = new wxTextCtrl( pOpenMVSParamsBoxSizer_->GetStaticBox(), ID_OPENMVSMINPOINTDISTANCETEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizerOpenMVSSurface->Add( pOpenMVSMinPointDistanceTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pOpenMVSMinPointDistanceSlider_ = new wxSlider( pOpenMVSParamsBoxSizer_->GetStaticBox(), ID_OPENMVSMINPOINTDISTANCESLIDER, 15, 0, 50, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_HORIZONTAL );
	pOpenMVSMinPointDistanceSlider_->SetToolTip( wxT("Minimum distance in pixels between the projections of two 3D points for them to count as different while triangulating (ReconstructMesh --min-point-distance). Higher values give coarser meshes, faster.") );

	fgSizerOpenMVSSurface->Add( pOpenMVSMinPointDistanceSlider_, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticTextOpenMVSSurf2 = new wxStaticText( pOpenMVSParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Smoothing iterations:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOpenMVSSurf2->Wrap( -1 );
	fgSizerOpenMVSSurface->Add( m_staticTextOpenMVSSurf2, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pOpenMVSSmoothIterationsTextCtrl_ = new wxTextCtrl( pOpenMVSParamsBoxSizer_->GetStaticBox(), ID_OPENMVSSMOOTHITERATIONSTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	fgSizerOpenMVSSurface->Add( pOpenMVSSmoothIterationsTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pOpenMVSSmoothIterationsSlider_ = new wxSlider( pOpenMVSParamsBoxSizer_->GetStaticBox(), ID_OPENMVSSMOOTHITERATIONSSLIDER, 2, 0, 10, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_HORIZONTAL );
	pOpenMVSSmoothIterationsSlider_->SetToolTip( wxT("Number of smoothing iterations applied to the reconstructed surface (--smooth). 0 disables smoothing.") );

	fgSizerOpenMVSSurface->Add( pOpenMVSSmoothIterationsSlider_, 0, wxALIGN_CENTER_VERTICAL|wxALL|wxEXPAND, 3 );

	m_staticTextOpenMVSSurf3 = new wxStaticText( pOpenMVSParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Refine mesh:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticTextOpenMVSSurf3->Wrap( -1 );
	fgSizerOpenMVSSurface->Add( m_staticTextOpenMVSSurf3, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pOpenMVSRefineMeshCheckBox_ = new wxCheckBox( pOpenMVSParamsBoxSizer_->GetStaticBox(), ID_OPENMVSREFINEMESHCHECKBOX, wxEmptyString, wxDefaultPosition, wxDefaultSize, 0 );
	pOpenMVSRefineMeshCheckBox_->SetToolTip( wxT("Runs RefineMesh after the reconstruction: a photometric refinement that recovers fine detail. Slow and memory-hungry on large scenes.") );

	fgSizerOpenMVSSurface->Add( pOpenMVSRefineMeshCheckBox_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	fgSizerOpenMVSSurface->Add( 0, 0, 1, wxEXPAND, 5 );


	pOpenMVSParamsBoxSizer_->Add( fgSizerOpenMVSSurface, 1, wxEXPAND, 3 );


	bSizerSurfaceContent->Add( pOpenMVSParamsBoxSizer_, 0, wxALL|wxEXPAND, 3 );

	wxString pColorizationMethodRadioBox_Choices[] = { wxT("Colored vertices"), wxT("Textures") };
	int pColorizationMethodRadioBox_NChoices = sizeof( pColorizationMethodRadioBox_Choices ) / sizeof( wxString );
	pColorizationMethodRadioBox_ = new wxRadioBox( pSurfaceScrolledWindow_, ID_PCOLORIZATIONMETHODRADIOBOX_, wxT("Colorization method"), wxDefaultPosition, wxDefaultSize, pColorizationMethodRadioBox_NChoices, pColorizationMethodRadioBox_Choices, 2, wxRA_SPECIFY_COLS );
	pColorizationMethodRadioBox_->SetSelection( 0 );
	bSizerSurfaceContent->Add( pColorizationMethodRadioBox_, 0, wxALL, 5 );

	pColVertParamsBoxSizer_ = new wxStaticBoxSizer( new wxStaticBox( pSurfaceScrolledWindow_, ID_COLVERTPARAMSBOXSIZER, wxT("Parameters for colorizing vertices") ), wxVERTICAL );

	wxBoxSizer* bSizer491;
	bSizer491 = new wxBoxSizer( wxHORIZONTAL );

	m_staticText51 = new wxStaticText( pColVertParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Number of neighbours:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText51->Wrap( -1 );
	bSizer491->Add( m_staticText51, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pColVertNumberOfNeighboursTextCtrl_ = new wxTextCtrl( pColVertParamsBoxSizer_->GetStaticBox(), ID_COLVERTNUMBEROFNEIGHBOURSTEXTCTRL, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxTE_READONLY );
	bSizer491->Add( pColVertNumberOfNeighboursTextCtrl_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	pColVertNumberOfNeighboursSlider_ = new wxSlider( pColVertParamsBoxSizer_->GetStaticBox(), ID_COLVERTNUMBEROFNEIGHBOURSSLIDER, 3, 1, 6, wxDefaultPosition, wxDefaultSize, wxSL_AUTOTICKS|wxSL_HORIZONTAL );
	pColVertNumberOfNeighboursSlider_->SetToolTip( wxT("Determines how many nearest neighbours are used to determine the color of a vertex") );

	bSizer491->Add( pColVertNumberOfNeighboursSlider_, 1, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	pColVertParamsBoxSizer_->Add( bSizer491, 0, wxEXPAND, 5 );


	bSizerSurfaceContent->Add( pColVertParamsBoxSizer_, 0, wxALL|wxEXPAND, 3 );

	pTexturizationParamsBoxSizer_ = new wxStaticBoxSizer( new wxStaticBox( pSurfaceScrolledWindow_, ID_TEXTURIZATIONPARAMSBOXSIZER, wxT("Texturization parameters") ), wxVERTICAL );

	wxFlexGridSizer* fgSizer12;
	fgSizer12 = new wxFlexGridSizer( 4, 2, 0, 0 );
	fgSizer12->AddGrowableCol( 1 );
	fgSizer12->SetFlexibleDirection( wxHORIZONTAL );
	fgSizer12->SetNonFlexibleGrowMode( wxFLEX_GROWMODE_SPECIFIED );

	m_staticText42 = new wxStaticText( pTexturizationParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Photometric outlier removal:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText42->Wrap( -1 );
	fgSizer12->Add( m_staticText42, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	wxString pTextOutlierRemovalChoice_Choices[] = { wxT("None"), wxT("Gauss clamping"), wxT("Gauss damping") };
	int pTextOutlierRemovalChoice_NChoices = sizeof( pTextOutlierRemovalChoice_Choices ) / sizeof( wxString );
	pTextOutlierRemovalChoice_ = new wxChoice( pTexturizationParamsBoxSizer_->GetStaticBox(), ID_TEXTOUTLIERREMOVALCHOICE, wxDefaultPosition, wxDefaultSize, pTextOutlierRemovalChoice_NChoices, pTextOutlierRemovalChoice_Choices, 0 );
	pTextOutlierRemovalChoice_->SetSelection( 0 );
	fgSizer12->Add( pTextOutlierRemovalChoice_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	m_staticText43 = new wxStaticText( pTexturizationParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Geometric visibility test:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText43->Wrap( -1 );
	fgSizer12->Add( m_staticText43, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pTextGeomVisTestCheckBox_ = new wxCheckBox( pTexturizationParamsBoxSizer_->GetStaticBox(), ID_TEXTGEOMVISTESTCHECKBOX, wxEmptyString, wxDefaultPosition, wxDefaultSize, 0 );
	pTextGeomVisTestCheckBox_->SetValue(true);
	fgSizer12->Add( pTextGeomVisTestCheckBox_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	m_staticText44 = new wxStaticText( pTexturizationParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Global seam leveling:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText44->Wrap( -1 );
	fgSizer12->Add( m_staticText44, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pTextGlobalSeamLevCheckBox_ = new wxCheckBox( pTexturizationParamsBoxSizer_->GetStaticBox(), ID_TEXTGLOBALSEAMLEVCHECKBOX, wxEmptyString, wxDefaultPosition, wxDefaultSize, 0 );
	pTextGlobalSeamLevCheckBox_->SetValue(true);
	fgSizer12->Add( pTextGlobalSeamLevCheckBox_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );

	m_staticText45 = new wxStaticText( pTexturizationParamsBoxSizer_->GetStaticBox(), wxID_ANY, wxT("Local seam leveling:"), wxDefaultPosition, wxDefaultSize, 0 );
	m_staticText45->Wrap( -1 );
	fgSizer12->Add( m_staticText45, 0, wxALIGN_CENTER_VERTICAL|wxALIGN_RIGHT|wxALL, 3 );

	pTextLocalSeamLevCheckBox_ = new wxCheckBox( pTexturizationParamsBoxSizer_->GetStaticBox(), ID_TEXTLOCALSEAMLEVCHECKBOX, wxEmptyString, wxDefaultPosition, wxDefaultSize, 0 );
	pTextLocalSeamLevCheckBox_->SetValue(true);
	fgSizer12->Add( pTextLocalSeamLevCheckBox_, 0, wxALIGN_CENTER_VERTICAL|wxALL, 3 );


	pTexturizationParamsBoxSizer_->Add( fgSizer12, 0, wxEXPAND, 5 );


	bSizerSurfaceContent->Add( pTexturizationParamsBoxSizer_, 0, wxALL|wxEXPAND, 3 );


	pSurfaceScrolledWindow_->SetSizer( bSizerSurfaceContent );
	pSurfaceScrolledWindow_->Layout();
	bSizerSurfaceContent->Fit( pSurfaceScrolledWindow_ );
	bSizer49->Add( pSurfaceScrolledWindow_, 1, wxEXPAND, 0 );

	m_sdbSizer7 = new wxStdDialogButtonSizer();
	m_sdbSizer7OK = new wxButton( pSurfacePanel_, wxID_OK );
	m_sdbSizer7->AddButton( m_sdbSizer7OK );
	m_sdbSizer7Cancel = new wxButton( pSurfacePanel_, wxID_CANCEL );
	m_sdbSizer7->AddButton( m_sdbSizer7Cancel );
	m_sdbSizer7->Realize();

	bSizer49->Add( m_sdbSizer7, 0, wxALL|wxEXPAND, 3 );


	pSurfacePanel_->SetSizer( bSizer49 );
	pSurfacePanel_->Layout();
	bSizer49->Fit( pSurfacePanel_ );
	bSizer48->Add( pSurfacePanel_, 1, wxEXPAND, 3 );


	this->SetSizer( bSizer48 );
	this->Layout();
	bSizer48->Fit( this );

	this->Centre( wxBOTH );
}

Regard3DSurfaceDialogBase::~Regard3DSurfaceDialogBase()
{
}

BEGIN_EVENT_TABLE( Regard3DPropertiesDialogBase, wxDialog )
	EVT_INIT_DIALOG( Regard3DPropertiesDialogBase::_wxFB_OnInitDialog )
END_EVENT_TABLE()

Regard3DPropertiesDialogBase::Regard3DPropertiesDialogBase( wxWindow* parent, wxWindowID id, const wxString& title, const wxPoint& pos, const wxSize& size, long style ) : wxDialog( parent, id, title, pos, size, style )
{
	this->SetSizeHints( wxSize( 500,300 ), wxDefaultSize );

	wxBoxSizer* bSizer54;
	bSizer54 = new wxBoxSizer( wxVERTICAL );

	pPopertiesPanel_ = new wxPanel( this, ID_POPERTIESPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer55;
	bSizer55 = new wxBoxSizer( wxVERTICAL );

	bSizer55->SetMinSize( wxSize( 500,-1 ) );
	wxStaticBoxSizer* sbSizer23;
	sbSizer23 = new wxStaticBoxSizer( new wxStaticBox( pPopertiesPanel_, wxID_ANY, wxT("Default project path") ), wxVERTICAL );

	pDefaultProjectPathDirPicker_ = new wxDirPickerCtrl( sbSizer23->GetStaticBox(), ID_DEFAULTPROJECTPATHDIRPICKER, wxEmptyString, wxT("Select a folder"), wxDefaultPosition, wxDefaultSize, wxDIRP_DEFAULT_STYLE|wxDIRP_DIR_MUST_EXIST|wxDIRP_USE_TEXTCTRL );
	sbSizer23->Add( pDefaultProjectPathDirPicker_, 1, wxALL|wxEXPAND, 3 );


	bSizer55->Add( sbSizer23, 0, wxALL|wxEXPAND, 3 );

	wxStaticBoxSizer* sbSizer25;
	sbSizer25 = new wxStaticBoxSizer( new wxStaticBox( pPopertiesPanel_, wxID_ANY, wxT("User camera DB location") ), wxVERTICAL );

	pUserCameraDBLocationDirPicker_ = new wxDirPickerCtrl( sbSizer25->GetStaticBox(), ID_USERCAMERADBLOCATIONDIRPICKER, wxEmptyString, wxT("Select a user camera DB location"), wxDefaultPosition, wxDefaultSize, wxDIRP_DEFAULT_STYLE|wxDIRP_DIR_MUST_EXIST|wxDIRP_USE_TEXTCTRL );
	sbSizer25->Add( pUserCameraDBLocationDirPicker_, 0, wxALL|wxEXPAND, 3 );


	bSizer55->Add( sbSizer25, 1, wxALL|wxEXPAND, 3 );

	wxString pMouseButtonRadioBox_Choices[] = { wxT("Middle mouse button: Zoom, Right mouse button: Move"), wxT("Middle mouse button: Move, Right mouse button: Zoom") };
	int pMouseButtonRadioBox_NChoices = sizeof( pMouseButtonRadioBox_Choices ) / sizeof( wxString );
	pMouseButtonRadioBox_ = new wxRadioBox( pPopertiesPanel_, ID_MOUSEBUTTONRADIOBOX, wxT("Mouse button assignment"), wxDefaultPosition, wxDefaultSize, pMouseButtonRadioBox_NChoices, pMouseButtonRadioBox_Choices, 1, wxRA_SPECIFY_COLS );
	pMouseButtonRadioBox_->SetSelection( 0 );
	bSizer55->Add( pMouseButtonRadioBox_, 0, wxALL|wxEXPAND, 3 );

	wxString pMouseWheelRadioBox_Choices[] = { wxT("Mouse wheel up: Zoom in, Mouse wheel down: Zoom out"), wxT("Mouse wheel up: Zoom out, Mouse wheel down: Zoom in") };
	int pMouseWheelRadioBox_NChoices = sizeof( pMouseWheelRadioBox_Choices ) / sizeof( wxString );
	pMouseWheelRadioBox_ = new wxRadioBox( pPopertiesPanel_, ID_MOUSEWHEELRADIOBOX, wxT("Mouse wheel direction"), wxDefaultPosition, wxDefaultSize, pMouseWheelRadioBox_NChoices, pMouseWheelRadioBox_Choices, 1, wxRA_SPECIFY_COLS );
	pMouseWheelRadioBox_->SetSelection( 0 );
	bSizer55->Add( pMouseWheelRadioBox_, 0, wxALL|wxEXPAND, 3 );


	bSizer55->Add( 0, 20, 1, wxEXPAND, 5 );

	m_sdbSizer8 = new wxStdDialogButtonSizer();
	m_sdbSizer8OK = new wxButton( pPopertiesPanel_, wxID_OK );
	m_sdbSizer8->AddButton( m_sdbSizer8OK );
	m_sdbSizer8Cancel = new wxButton( pPopertiesPanel_, wxID_CANCEL );
	m_sdbSizer8->AddButton( m_sdbSizer8Cancel );
	m_sdbSizer8->Realize();

	bSizer55->Add( m_sdbSizer8, 0, wxALL|wxEXPAND, 3 );


	pPopertiesPanel_->SetSizer( bSizer55 );
	pPopertiesPanel_->Layout();
	bSizer55->Fit( pPopertiesPanel_ );
	bSizer54->Add( pPopertiesPanel_, 1, wxEXPAND, 3 );


	this->SetSizer( bSizer54 );
	this->Layout();
	bSizer54->Fit( this );

	this->Centre( wxBOTH );
}

Regard3DPropertiesDialogBase::~Regard3DPropertiesDialogBase()
{
}

BEGIN_EVENT_TABLE( Regard3DUserCameraDBDialogBase, wxDialog )
	EVT_INIT_DIALOG( Regard3DUserCameraDBDialogBase::_wxFB_OnInitDialog )
	EVT_BUTTON( ID_DELETESELECTEDITEMBUTTON, Regard3DUserCameraDBDialogBase::_wxFB_OnDeleteSelectedEntryButtonClicked )
	EVT_BUTTON( ID_DELETEDBBUTTON, Regard3DUserCameraDBDialogBase::_wxFB_OnDeleteAllEntriesButtonClicked )
END_EVENT_TABLE()

Regard3DUserCameraDBDialogBase::Regard3DUserCameraDBDialogBase( wxWindow* parent, wxWindowID id, const wxString& title, const wxPoint& pos, const wxSize& size, long style ) : wxDialog( parent, id, title, pos, size, style )
{
	this->SetSizeHints( wxDefaultSize, wxDefaultSize );

	wxBoxSizer* bSizer57;
	bSizer57 = new wxBoxSizer( wxVERTICAL );

	pUserCameraDBPanel_ = new wxPanel( this, ID_USERCAMERADBPANEL, wxDefaultPosition, wxDefaultSize, wxTAB_TRAVERSAL );
	wxBoxSizer* bSizer58;
	bSizer58 = new wxBoxSizer( wxVERTICAL );

	pUserCameraDBListCtrl_ = new wxListCtrl( pUserCameraDBPanel_, ID_USERCAMERADBLISTCTRL, wxDefaultPosition, wxDefaultSize, wxLC_NO_SORT_HEADER|wxLC_REPORT );
	pUserCameraDBListCtrl_->SetMinSize( wxSize( 600,400 ) );

	bSizer58->Add( pUserCameraDBListCtrl_, 0, wxALL, 5 );

	wxBoxSizer* bSizer59;
	bSizer59 = new wxBoxSizer( wxHORIZONTAL );


	bSizer59->Add( 0, 0, 1, wxEXPAND, 5 );

	pDeleteSelectedItemButton_ = new wxButton( pUserCameraDBPanel_, ID_DELETESELECTEDITEMBUTTON, wxT("Delete"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer59->Add( pDeleteSelectedItemButton_, 0, wxALL, 3 );


	bSizer59->Add( 0, 0, 1, wxEXPAND, 5 );

	pDeleteDBButton_ = new wxButton( pUserCameraDBPanel_, ID_DELETEDBBUTTON, wxT("Delete all entries"), wxDefaultPosition, wxDefaultSize, 0 );
	bSizer59->Add( pDeleteDBButton_, 0, wxALL, 3 );


	bSizer59->Add( 0, 0, 1, wxEXPAND, 5 );


	bSizer58->Add( bSizer59, 1, wxEXPAND, 5 );

	m_sdbSizer9 = new wxStdDialogButtonSizer();
	m_sdbSizer9OK = new wxButton( pUserCameraDBPanel_, wxID_OK );
	m_sdbSizer9->AddButton( m_sdbSizer9OK );
	m_sdbSizer9->Realize();

	bSizer58->Add( m_sdbSizer9, 1, wxEXPAND, 5 );


	pUserCameraDBPanel_->SetSizer( bSizer58 );
	pUserCameraDBPanel_->Layout();
	bSizer58->Fit( pUserCameraDBPanel_ );
	bSizer57->Add( pUserCameraDBPanel_, 1, wxEXPAND, 5 );


	this->SetSizer( bSizer57 );
	this->Layout();
	bSizer57->Fit( this );

	this->Centre( wxBOTH );
}

Regard3DUserCameraDBDialogBase::~Regard3DUserCameraDBDialogBase()
{
}
