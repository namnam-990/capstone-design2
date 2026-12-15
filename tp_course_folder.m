function folder=tp_course_folder()
here=fileparts(mfilename('fullpath'));
bundled=fullfile(here,'course','term');
if isfolder(fullfile(bundled,'TP_manual'))
    folder=bundled;
    return
end
root=dir(fullfile(here,'..','1_2026-2*'));
root=root([root.isdir]);
assert(numel(root)==1,'Cannot identify the course material folder.');
term=dir(fullfile(root.folder,root.name,'60-*'));
term=term([term.isdir]);
assert(numel(term)==1,'Cannot identify the term project course folder.');
folder=fullfile(term.folder,term.name);
end
