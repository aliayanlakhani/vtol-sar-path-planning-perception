function root = oc_root()
%OC_ROOT Repository root (folder that contains model/), found from this file.
root = fileparts(mfilename('fullpath'));
while ~exist(fullfile(root, 'model'), 'dir')
    prev = root; root = fileparts(root);
    if strcmp(root, prev), error('oc_root:notFound', 'Repository root with model/ not found.'); end
end
end